/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#include <pinocchio/fwd.hpp>
#include "wolf_planner_interface/visualization/PlannerVisualization.h"
#include "wolf_planner_interface/ContactMode.h"
#include "wolf_planner_interface/ros2/Parameters.h"
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <cmath>
#include <stdexcept>

namespace wolf_planner {
namespace {
geometry_msgs::msg::Point point(const Eigen::Vector3d& vector) {
  geometry_msgs::msg::Point message;
  message.x = vector.x(); message.y = vector.y(); message.z = vector.z();
  return message;
}
}  // namespace

PlannerVisualization::PlannerVisualization(const rclcpp::Node::SharedPtr& node,
    std::shared_ptr<LeggedInterface> robot, const std::string& prefix, const std::string& frame)
    : node_(node), robot_(std::move(robot)), frame_(frame),
      collisions_(parameter(node, "visualize_collisions", false)) {
  const double frequency = parameter(node, "visualization_frequency", 10.0);
  if (!std::isfinite(frequency) || frequency <= 0) throw std::invalid_argument("visualization_frequency must be positive");
  period_ = 1.0 / frequency;
  pathPublisher_ = node->create_publisher<nav_msgs::msg::Path>(prefix + "/predicted_path", 1);
  markerPublisher_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(prefix + "/markers", 1);
}

void PlannerVisualization::update(const ocs2::PrimalSolution& policy,
    const std::vector<Eigen::Vector3d>& feet, const std::vector<Eigen::Vector3d>& forces, std::size_t mode) {
  const auto now = std::chrono::steady_clock::now();
  if (std::chrono::duration<double>(now - lastUpdate_).count() < period_) return;
  lastUpdate_ = now;
  std_msgs::msg::Header header;
  header.frame_id = frame_;
  header.stamp = node_->now();
  if (pathPublisher_->get_subscription_count() != 0) {
    nav_msgs::msg::Path path;
    path.header = header;
    path.poses.reserve(policy.stateTrajectory_.size());
    for (const auto& state : policy.stateTrajectory_) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = header;
      pose.pose.position = point(state.segment<3>(6));
      const Eigen::Vector3d angles = state.segment<3>(9);
      const Eigen::Quaterniond rotation(ocs2::getRotationMatrixFromZyxEulerAngles(angles));
      pose.pose.orientation.x = rotation.x(); pose.pose.orientation.y = rotation.y();
      pose.pose.orientation.z = rotation.z(); pose.pose.orientation.w = rotation.w();
      path.poses.push_back(std::move(pose));
    }
    pathPublisher_->publish(path);
  }
  if (markerPublisher_->get_subscription_count() == 0) return;
  visualization_msgs::msg::MarkerArray markers;
  const auto contacts = decodeContactMode(mode);
  for (std::size_t index = 0; index < feet.size(); ++index) {
    visualization_msgs::msg::Marker foot;
    foot.header = header;
    foot.ns = "contacts";
    foot.id = static_cast<int>(index);
    foot.type = visualization_msgs::msg::Marker::SPHERE;
    foot.action = visualization_msgs::msg::Marker::ADD;
    foot.pose.position = point(feet[index]);
    foot.pose.orientation.w = 1.0;
    foot.scale.x = foot.scale.y = foot.scale.z = 0.04;
    foot.color.a = 1.0;
    foot.color.r = contacts[index] ? 0.1F : 1.0F;
    foot.color.g = contacts[index] ? 0.9F : 0.5F;
    markers.markers.push_back(foot);
    foot.ns = "contact_forces";
    foot.type = visualization_msgs::msg::Marker::ARROW;
    foot.pose.position = geometry_msgs::msg::Point{};
    foot.points = {point(feet[index]), point(feet[index] + 0.002 * forces[index])};
    foot.scale.x = 0.008; foot.scale.y = 0.015; foot.scale.z = 0.025;
    markers.markers.push_back(std::move(foot));
  }
  if (collisions_) {
    const auto distances = robot_->getGeometryInterface().computeDistances(robot_->getPinocchioInterface());
    for (std::size_t index = 0; index < distances.size(); ++index) {
      const auto& distance = distances[index];
      visualization_msgs::msg::Marker line;
      line.header = header; line.ns = "collision_distances"; line.id = static_cast<int>(index);
      line.type = visualization_msgs::msg::Marker::LINE_LIST;
      line.action = visualization_msgs::msg::Marker::ADD;
      line.pose.orientation.w = 1.0;
      line.scale.x = 0.006;
      line.color.a = 1.0; line.color.r = distance.min_distance < 0.05 ? 1.0F : 0.1F;
      line.color.g = distance.min_distance < 0.05 ? 0.1F : 1.0F;
      line.points = {point(distance.nearest_points[0]), point(distance.nearest_points[1])};
      markers.markers.push_back(std::move(line));
    }
  }
  markerPublisher_->publish(markers);
}

}  // namespace wolf_planner

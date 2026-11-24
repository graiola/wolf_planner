/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#include "wolf_planner_adaptive/synchronized_module/OdomReceiver.h"
#include "wolf_planner_adaptive/SensorValidation.h"
#include <wolf_planner_interface/ros2/Parameters.h>

namespace wolf_planner {
OdomReceiver::OdomReceiver(const rclcpp::Node::SharedPtr& node, std::shared_ptr<OdomEstimator> estimator,
    const std::string& /*robotName*/, const std::string& worldFrame)
    : node_(node), ptr_(std::move(estimator)), worldFrame_(worldFrame),
      timeout_(parameter<double>(node, "sensor_timeout", 0.5)) {
  if (!std::isfinite(timeout_) || timeout_ <= 0.0) {
    throw std::invalid_argument("sensor_timeout must be finite and positive");
  }
  const auto topic = parameter<std::string>(node, "odometry_topic", "odometry/robot");
  subscriber_ = node->create_subscription<nav_msgs::msg::Odometry>(topic, rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { odomCallback(msg); });
}

void OdomReceiver::preSolverRun(scalar_t, scalar_t, const vector_t& state, const ReferenceManagerInterface&) {
  std::lock_guard<std::mutex> lock(mutex_);
  const bool fresh = received_ && std::chrono::duration<double>(std::chrono::steady_clock::now() - receivedAt_).count() <= timeout_;
  if (fresh) {
    ptr_->setBaseLinearVelocity(baseLinearVelocity_);
    ptr_->setBaseAngularVelocity(baseAngularVelocity_);
    return;
  }
  // The first three state entries are COM velocity (linear momentum / mass)
  // in the planning frame. They provide a consistent reflex direction when an
  // external odometry frame cannot be used without an explicit transform.
  vector3_t velocity = vector3_t::Zero();
  if (state.size() >= 3 && state.head<3>().allFinite()) velocity = state.head<3>();
  ptr_->setBaseLinearVelocity(velocity);
  ptr_->setBaseAngularVelocity(vector3_t::Zero());
}

void OdomReceiver::odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
  try {
    if (msg->header.frame_id != worldFrame_ || msg->child_frame_id.empty()) {
      throw std::invalid_argument("Odometry frame differs from planning_frame; using centroidal velocity for reflex direction");
    }
    const auto& q = msg->pose.pose.orientation;
    const Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
    const auto& linear = msg->twist.twist.linear;
    const auto& angular = msg->twist.twist.angular;
    const auto worldLinear = rotateOdometryVelocity(orientation, vector3_t(linear.x, linear.y, linear.z));
    const auto worldAngular = rotateOdometryVelocity(orientation, vector3_t(angular.x, angular.y, angular.z));
    std::lock_guard<std::mutex> lock(mutex_);
    baseLinearVelocity_ = worldLinear;
    baseAngularVelocity_ = worldAngular;
    receivedAt_ = std::chrono::steady_clock::now();
    received_ = true;
  } catch (const std::exception& error) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "Ignoring odometry sample: %s", error.what());
  }
}
}  // namespace wolf_planner

/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <pinocchio/fwd.hpp>
#include <chrono>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <ocs2_oc/oc_data/PrimalSolution.h>
#include "wolf_planner_interface/LeggedInterface.h"

namespace wolf_planner {

/** Small ROS 2 view of the local solver, independent of the upstream ROS 1 tools. */
class PlannerVisualization {
 public:
  PlannerVisualization(const rclcpp::Node::SharedPtr& node, std::shared_ptr<LeggedInterface> robot,
                       const std::string& prefix, const std::string& frame);
  void update(const ocs2::PrimalSolution& policy, const std::vector<Eigen::Vector3d>& feet,
              const std::vector<Eigen::Vector3d>& forces, std::size_t mode);
 private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<LeggedInterface> robot_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pathPublisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markerPublisher_;
  std::string frame_;
  double period_;
  bool collisions_;
  std::chrono::steady_clock::time_point lastUpdate_{};
};

}  // namespace wolf_planner

/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <chrono>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <ocs2_core/Types.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>
#include "wolf_planner_adaptive/OdomEstimator.h"

namespace wolf_planner {
using namespace ocs2;
using namespace legged_robot;

class OdomReceiver final : public SolverSynchronizedModule {
 public:
  OdomReceiver(const rclcpp::Node::SharedPtr& node,
      std::shared_ptr<OdomEstimator> estimator, const std::string& robotName,
      const std::string& worldFrame = "world");

  void preSolverRun(scalar_t initTime, scalar_t finalTime, const vector_t& currentState,
      const ReferenceManagerInterface& referenceManager) override;
  void postSolverRun(const PrimalSolution&) override {}

 private:
  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<OdomEstimator> ptr_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscriber_;
  std::string worldFrame_;
  std::mutex mutex_;
  vector3_t baseLinearVelocity_{vector3_t::Zero()};
  vector3_t baseAngularVelocity_{vector3_t::Zero()};
  std::chrono::steady_clock::time_point receivedAt_{};
  double timeout_;
  bool received_{false};
};
}  // namespace wolf_planner

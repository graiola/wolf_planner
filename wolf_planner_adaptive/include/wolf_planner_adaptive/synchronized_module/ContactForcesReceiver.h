/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <chrono>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <wolf_msgs/msg/contact_forces.hpp>
#include <ocs2_core/Types.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>
#include "wolf_planner_adaptive/ContactForcesEstimator.h"

namespace wolf_planner {
using namespace ocs2;
using namespace legged_robot;

class ContactForcesReceiver final : public SolverSynchronizedModule {
 public:
  ContactForcesReceiver(const rclcpp::Node::SharedPtr& node,
      std::shared_ptr<ContactForcesEstimator> estimator, const std::string& robotName,
      const std::vector<std::string>& contactNames,
      const std::string& worldFrame = "world");

  void preSolverRun(scalar_t initTime, scalar_t finalTime, const vector_t& currentState,
      const ReferenceManagerInterface& referenceManager) override;
  void postSolverRun(const PrimalSolution&) override {}

 private:
  void contactForcesCallback(const wolf_msgs::msg::ContactForces::ConstSharedPtr msg);
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<ContactForcesEstimator> ptr_;
  rclcpp::Subscription<wolf_msgs::msg::ContactForces>::SharedPtr subscriber_;
  std::string worldFrame_;
  std::mutex mutex_;
  std::vector<std::string> contactNames_;
  std::vector<vector3_t> contactForces_;
  std::vector<bool> contactStates_;
  std::chrono::steady_clock::time_point receivedAt_{};
  double timeout_;
  bool received_{false};
};
}  // namespace wolf_planner

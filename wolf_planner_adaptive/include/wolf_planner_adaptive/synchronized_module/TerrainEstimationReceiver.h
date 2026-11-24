/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <chrono>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <wolf_msgs/msg/terrain_estimation.hpp>
#include <ocs2_core/Types.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>
#include "wolf_planner_adaptive/TerrainEstimator.h"

namespace wolf_planner {
using namespace ocs2;
using namespace legged_robot;

class TerrainEstimationReceiver final : public SolverSynchronizedModule {
 public:
  TerrainEstimationReceiver(const rclcpp::Node::SharedPtr& node,
      std::shared_ptr<TerrainEstimator> estimator, const std::string& robotName,
      const std::string& worldFrame = "world");

  void preSolverRun(scalar_t initTime, scalar_t finalTime, const vector_t& currentState,
      const ReferenceManagerInterface& referenceManager) override;
  void postSolverRun(const PrimalSolution&) override {}

 private:
  void terrainEstimationCallback(const wolf_msgs::msg::TerrainEstimation::ConstSharedPtr msg);
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<TerrainEstimator> ptr_;
  rclcpp::Subscription<wolf_msgs::msg::TerrainEstimation>::SharedPtr subscriber_;
  std::string worldFrame_;
  std::mutex mutex_;
  vector3_t terrainNormal_{vector3_t::UnitZ()};
  vector3_t terrainCenter_{vector3_t::Zero()};
  bool updated_{false};
};
}  // namespace wolf_planner

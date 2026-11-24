/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#include "wolf_planner_adaptive/synchronized_module/TerrainEstimationReceiver.h"
#include "wolf_planner_adaptive/SensorValidation.h"
#include <wolf_planner_interface/ros2/Parameters.h>

namespace wolf_planner {
TerrainEstimationReceiver::TerrainEstimationReceiver(const rclcpp::Node::SharedPtr& node,
    std::shared_ptr<TerrainEstimator> estimator, const std::string& /*robotName*/, const std::string& worldFrame)
    : node_(node), ptr_(std::move(estimator)), worldFrame_(worldFrame) {
  const auto topic = parameter<std::string>(node, "terrain_topic", parameter<std::string>(node, "controller_prefix", "wolf_controller") + "/terrain_estimation");
  subscriber_ = node->create_subscription<wolf_msgs::msg::TerrainEstimation>(topic, rclcpp::SensorDataQoS(),
      [this](wolf_msgs::msg::TerrainEstimation::ConstSharedPtr msg) { terrainEstimationCallback(msg); });
}

void TerrainEstimationReceiver::preSolverRun(scalar_t, scalar_t, const vector_t&, const ReferenceManagerInterface&) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!updated_) return;
  ptr_->setTerrainNormal(terrainNormal_);
  ptr_->setTerrainCenter(terrainCenter_);
  updated_ = false;
}

void TerrainEstimationReceiver::terrainEstimationCallback(const wolf_msgs::msg::TerrainEstimation::ConstSharedPtr msg) {
  try {
    if (msg->header.frame_id != worldFrame_) {
      throw std::invalid_argument("Terrain frame differs from planning_frame");
    }
    const auto& n = msg->terrain_normal;
    const auto normal = validatedTerrainNormal(vector3_t(n.x, n.y, n.z));
    const auto& p = msg->central_point;
    const vector3_t center(p.x, p.y, p.z);
    if (!center.allFinite()) throw std::invalid_argument("Non-finite terrain center");
    std::lock_guard<std::mutex> lock(mutex_);
    terrainNormal_ = normal;
    terrainCenter_ = center;
    updated_ = true;
  } catch (const std::exception& error) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "Ignoring terrain sample: %s", error.what());
  }
}
}  // namespace wolf_planner

/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#include <pinocchio/fwd.hpp>
#include "wolf_planner/WolfPlannerRos.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  {
    const auto node = std::make_shared<rclcpp::Node>("wolf_planner");
    try {
      wolf_planner::WolfPlannerRos planner(node);
      if (!planner.init()) throw std::runtime_error("Planner initialization failed");
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(node);
      executor.spin();
    } catch (const std::exception& error) {
      RCLCPP_FATAL(node->get_logger(), "%s", error.what());
      result = 1;
    }
  }
  rclcpp::shutdown();
  return result;
}

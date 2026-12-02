/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <string>

namespace wolf_planner {

template <typename T>
T parameter(const rclcpp::Node::SharedPtr& node, const std::string& name, const T& defaultValue) {
  if (!node->has_parameter(name)) return node->declare_parameter<T>(name, defaultValue);
  return node->get_parameter(name).get_value<T>();
}

/** Distinct DDS domains can legitimately contain the same fully qualified name. */
inline std::string modelCacheNodeIdentity(const rclcpp::Node::SharedPtr& node) {
  return std::to_string(node->get_node_base_interface()->get_context()->get_domain_id()) + ":" +
      node->get_fully_qualified_name();
}

}  // namespace wolf_planner

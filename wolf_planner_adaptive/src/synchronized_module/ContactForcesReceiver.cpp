/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#include "wolf_planner_adaptive/synchronized_module/ContactForcesReceiver.h"
#include "wolf_planner_adaptive/SensorValidation.h"
#include <wolf_planner_interface/ros2/Parameters.h>

namespace wolf_planner {
ContactForcesReceiver::ContactForcesReceiver(const rclcpp::Node::SharedPtr& node,
    std::shared_ptr<ContactForcesEstimator> estimator, const std::string& /*robotName*/,
    const std::vector<std::string>& contactNames, const std::string& worldFrame)
    : node_(node), ptr_(std::move(estimator)), worldFrame_(worldFrame), contactNames_(contactNames),
      contactForces_(4, vector3_t::Zero()), contactStates_(4, false),
      timeout_(parameter<double>(node, "sensor_timeout", 0.5)) {
  contactPermutation(contactNames_, contactNames_);
  if (!std::isfinite(timeout_) || timeout_ <= 0.0) {
    throw std::invalid_argument("sensor_timeout must be finite and positive");
  }
  ptr_->setContactNames(contactNames_);
  const auto topic = parameter<std::string>(node, "contact_forces_topic", parameter<std::string>(node, "controller_prefix", "wolf_controller") + "/contact_forces");
  subscriber_ = node->create_subscription<wolf_msgs::msg::ContactForces>(topic, rclcpp::SensorDataQoS(),
      [this](wolf_msgs::msg::ContactForces::ConstSharedPtr msg) { contactForcesCallback(msg); });
}

void ContactForcesReceiver::preSolverRun(scalar_t, scalar_t, const vector_t&, const ReferenceManagerInterface&) {
  std::lock_guard<std::mutex> lock(mutex_);
  const bool fresh = received_ && std::chrono::duration<double>(std::chrono::steady_clock::now() - receivedAt_).count() <= timeout_;
  if (!fresh) {
    std::fill(contactForces_.begin(), contactForces_.end(), vector3_t::Zero());
    std::fill(contactStates_.begin(), contactStates_.end(), false);
  }
  // Only the solver thread touches the estimator. Stale measurements must not
  // keep triggering obstacle reflexes after the producer has stopped.
  ptr_->setContactForces(contactForces_);
  ptr_->setContactStates(contactStates_);
}

void ContactForcesReceiver::contactForcesCallback(const wolf_msgs::msg::ContactForces::ConstSharedPtr msg) {
  try {
    if (msg->header.frame_id != worldFrame_ || msg->name.size() != msg->contact_forces.size() ||
        msg->name.size() != msg->contact.size()) {
      throw std::invalid_argument("Contact sample has inconsistent arrays or a different planning frame");
    }
    const auto order = contactPermutation(msg->name, contactNames_);
    std::vector<vector3_t> forces(4);
    std::vector<bool> states(4);
    for (std::size_t i = 0; i < order.size(); ++i) {
      const auto& force = msg->contact_forces[order[i]].force;
      forces[i] = vector3_t(force.x, force.y, force.z);
      if (!forces[i].allFinite()) throw std::invalid_argument("Non-finite contact force");
      states[i] = msg->contact[order[i]];
    }
    std::lock_guard<std::mutex> lock(mutex_);
    contactForces_ = std::move(forces);
    contactStates_ = std::move(states);
    receivedAt_ = std::chrono::steady_clock::now();
    received_ = true;
  } catch (const std::exception& error) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "Ignoring contact sample: %s", error.what());
  }
}
}  // namespace wolf_planner

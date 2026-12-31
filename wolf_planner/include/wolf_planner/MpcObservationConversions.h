/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <ocs2_mpc/SystemObservation.h>
#include <wolf_msgs/msg/mpc_observation.hpp>

namespace wolf_planner::mpc_observation_conversions {
// Validate dimensions, finite data, nonnegative model time and the four-contact mode mask before conversion.
inline bool validMessage(const wolf_msgs::msg::MpcObservation& message,
                         std::size_t stateDimension, std::size_t inputDimension) {
  const auto finite = [](float value) { return std::isfinite(value); };
  return std::isfinite(message.time) && message.time >= 0 && message.mode >= 0 && message.mode <= 15 &&
      message.state.value.size() == stateDimension && message.input.value.size() == inputDimension &&
      std::all_of(message.state.value.begin(), message.state.value.end(), finite) &&
      std::all_of(message.input.value.begin(), message.input.value.end(), finite);
}

inline wolf_msgs::msg::MpcObservation createMessage(const ocs2::SystemObservation& observation) {
  wolf_msgs::msg::MpcObservation message;
  message.time = observation.time;
  message.mode = static_cast<std::int8_t>(observation.mode);
  message.state.value.resize(observation.state.size());
  message.input.value.resize(observation.input.size());
  for (Eigen::Index index = 0; index < observation.state.size(); ++index) message.state.value[index] = static_cast<float>(observation.state(index));
  for (Eigen::Index index = 0; index < observation.input.size(); ++index) message.input.value[index] = static_cast<float>(observation.input(index));
  return message;
}

// Caller validates the message with validMessage() before mapping the float32 vectors.
inline ocs2::SystemObservation readMessage(const wolf_msgs::msg::MpcObservation& message) {
  ocs2::SystemObservation observation;
  observation.time = message.time;
  observation.mode = static_cast<std::size_t>(message.mode);
  observation.state = Eigen::Map<const Eigen::VectorXf>(message.state.value.data(), message.state.value.size()).cast<ocs2::scalar_t>();
  observation.input = Eigen::Map<const Eigen::VectorXf>(message.input.value.data(), message.input.value.size()).cast<ocs2::scalar_t>();
  return observation;
}
}  // namespace wolf_planner::mpc_observation_conversions

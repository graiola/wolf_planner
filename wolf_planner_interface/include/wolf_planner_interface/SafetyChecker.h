/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <cmath>
#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_mpc/SystemObservation.h>

namespace wolf_planner {
/** Last local guard before emitting a policy; it does not replace controller limits. */
class SafetyChecker {
 public:
  explicit SafetyChecker(const ocs2::CentroidalModelInfo& info) : info_(info) {}

  bool check(const ocs2::SystemObservation& observation, const ocs2::vector_t& state,
      const ocs2::vector_t& input) const {
    return std::isfinite(observation.time) && validState(observation.state) && validState(state) &&
        input.size() == info_.inputDim && input.allFinite();
  }

 private:
  bool validState(const ocs2::vector_t& state) const {
    if (state.size() != info_.stateDim || !state.allFinite()) return false;
    const auto pose = ocs2::centroidal_model::getBasePose(state, info_);
    const double halfPi = std::acos(-1.0) / 2.0;
    // ZYX coordinate conversion is singular at +/-90 degree pitch. Reject
    // inverted roll as well, in measured and planned states alike.
    return std::abs(pose(4)) < halfPi && std::abs(pose(5)) < halfPi;
  }
  const ocs2::CentroidalModelInfo& info_;
};
}  // namespace wolf_planner

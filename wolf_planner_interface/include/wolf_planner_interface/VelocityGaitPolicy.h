/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <cmath>
#include <stdexcept>

namespace wolf_planner {

/** Hysteresis for automatic gait selection from a body velocity command.
 *
 * Linear thresholds are planar speed in m/s; angular thresholds are yaw rate
 * magnitude in rad/s. A stopped robot needs the start threshold to move again.
 * A moving robot stays moving until both components reach their stop bands.
 */
class VelocityGaitPolicy {
 public:
  VelocityGaitPolicy(double linearStart, double linearStop, double angularStart, double angularStop)
      : linearStart_(linearStart), linearStop_(linearStop),
        angularStart_(angularStart), angularStop_(angularStop) {
    if (!validThresholds(linearStart, linearStop) || !validThresholds(angularStart, angularStop)) {
      throw std::invalid_argument("Gait thresholds require finite start > stop >= 0 for linear speed and yaw rate");
    }
  }

  bool update(double planarSpeed, double yawRate) {
    if (!std::isfinite(planarSpeed) || !std::isfinite(yawRate) || planarSpeed < 0.0) {
      reset();
      return false;
    }
    const double linear = moving_ ? linearStop_ : linearStart_;
    const double angular = moving_ ? angularStop_ : angularStart_;
    moving_ = planarSpeed > linear || std::abs(yawRate) > angular;
    return moving_;
  }

  void reset() { moving_ = false; }
  bool moving() const { return moving_; }

 private:
  static bool validThresholds(double start, double stop) {
    return std::isfinite(start) && std::isfinite(stop) && start > stop && stop >= 0.0;
  }

  double linearStart_, linearStop_, angularStart_, angularStop_;
  bool moving_ = false;
};

}  // namespace wolf_planner

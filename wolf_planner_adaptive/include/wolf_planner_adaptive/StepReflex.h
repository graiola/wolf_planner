/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wolf_planner {
/** Count distinct impacts with time-based hysteresis/decay, independent of MPC rate. */
class StepReflex {
 public:
  void update(bool impact, double time) {
    if (!std::isfinite(time) || time < 0.0) throw std::invalid_argument("Invalid reflex time");
    // A new MPC session has its own zero-based clock. Never retain a reflex
    // accumulated before the previous stop across that epoch boundary.
    if (time < lastUpdate_) *this = StepReflex{};
    lastUpdate_ = time;
    if (impact) {
      if (!active_) count_ = std::min(count_ + 1, 5);
      active_ = true;
      lastImpact_ = time;
      nextDecay_ = time + 0.5;
      return;
    }
    if (active_ && time - lastImpact_ >= 0.1) active_ = false;
    if (!active_ && count_ > 0 && time >= nextDecay_) {
      const double intervals = std::floor((time - nextDecay_) / 0.5) + 1.0;
      count_ -= static_cast<int>(std::min(intervals, static_cast<double>(count_)));
      nextDecay_ += intervals * 0.5;
    }
  }
  int count() const { return count_; }
  bool active() const { return active_; }
 private:
  int count_ = 0;
  bool active_ = false;
  double lastUpdate_ = 0.0;
  double lastImpact_ = 0.0;
  double nextDecay_ = 0.0;
};
}  // namespace wolf_planner

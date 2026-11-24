/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once
#include "wolf_planner_interface/PlannerInterface.h"

namespace wolf_planner {
class AdaptivePlanner final : public PlannerInterface {
 protected:
  void setupLeggedInterface(const std::string& taskFile, const std::string& urdfFile,
                           const std::string& referenceFile, bool verbose) override;
  void setupSynchronizedModules() override;
};
}  // namespace wolf_planner

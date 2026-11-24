/*
 * SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */

#pragma once

#include "wolf_planner_interface/LeggedInterface.h"

namespace wolf_planner {
using namespace ocs2;
using namespace legged_robot;

class AdaptivePlannerRobotInterface : public LeggedInterface {
 public:
  AdaptivePlannerRobotInterface(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile,
                  bool useHardFrictionConeConstraint = true);

  ~AdaptivePlannerRobotInterface() override = default;

 protected:
  std::unique_ptr<StateInputConstraint> getFrictionConeConstraint(
      size_t contactPointIndex, scalar_t frictionCoefficient) override;

  void setupReferenceManager(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile,
                                     bool verbose) override;
  void setupPreComputation(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile,
                                   bool verbose) override;
};

}  // namespace wolf_planner

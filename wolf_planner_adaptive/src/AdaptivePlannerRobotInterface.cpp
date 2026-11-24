/*
 * SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */

#include "wolf_planner_adaptive/AdaptivePlannerRobotInterface.h"
#include "wolf_planner_adaptive/constraint/AdaptiveFrictionConeConstraint.h"

#include <cmath>
#include <stdexcept>

#include "wolf_planner_adaptive/AdaptivePlannerPreComputation.h"
#include "wolf_planner_adaptive/AdaptivePlannerReferenceManager.h"
#include "wolf_planner_adaptive/TerrainEstimator.h"
#include "wolf_planner_adaptive/ContactForcesEstimator.h"
#include "wolf_planner_adaptive/OdomEstimator.h"

namespace wolf_planner {

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
AdaptivePlannerRobotInterface::AdaptivePlannerRobotInterface(const std::string &taskFile, const std::string &urdfFile, const std::string &referenceFile, bool useHardFrictionConeConstraint)
  : LeggedInterface(taskFile,urdfFile,referenceFile,useHardFrictionConeConstraint)
{
}

void AdaptivePlannerRobotInterface::setupReferenceManager(const std::string& taskFile, const std::string& /*urdfFile*/, const std::string& referenceFile, bool verbose) {
  auto swingTrajectoryPlanner = std::make_unique<SwingTrajectoryPlanner>(loadSwingTrajectorySettings(taskFile, "swing_trajectory_config", verbose), 4);
  auto terrainEstimator = std::make_unique<TerrainEstimator>();
  auto contactForcesEstimator = std::make_unique<ContactForcesEstimator>();
  auto odomEstimator = std::make_unique<OdomEstimator>();
  scalar_t comHeight = 0;
  scalar_t stepReflexHeight = 0;
  scalar_t forceThreshold = 0;
  loadData::loadCppDataType(referenceFile, "comHeight", comHeight);
  loadData::loadCppDataType(referenceFile, "stepReflexHeight", stepReflexHeight);
  loadData::loadCppDataType(referenceFile, "forceThreshold", forceThreshold);
  if (!std::isfinite(comHeight) || comHeight <= 0.0 ||
      !std::isfinite(stepReflexHeight) || stepReflexHeight < 0.0 ||
      !std::isfinite(forceThreshold) || forceThreshold <= 0.0) {
    throw std::invalid_argument("Adaptive reference requires finite comHeight > 0, stepReflexHeight >= 0, and forceThreshold > 0");
  }

  referenceManagerPtr_ = std::make_shared<AdaptivePlannerReferenceManager>(centroidalModelInfo_,loadGaitSchedule(referenceFile, verbose), std::move(swingTrajectoryPlanner),
                                                                           std::move(terrainEstimator),
                                                                           std::move(contactForcesEstimator),
                                                                           std::move(odomEstimator),
                                                                           comHeight,stepReflexHeight,forceThreshold);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void AdaptivePlannerRobotInterface::setupPreComputation(const std::string& /*taskFile*/, const std::string& /*urdfFile*/, const std::string& /*referenceFile*/, bool /*verbose*/) {
  problemPtr_->preComputationPtr = std::make_unique<AdaptivePlannerPreComputation>(
      *pinocchioInterfacePtr_, centroidalModelInfo_,
        *referenceManagerPtr_->getSwingTrajectoryPlanner(),
        *dynamic_cast<AdaptivePlannerReferenceManager&>(*referenceManagerPtr_).getTerrainEstimator(), modelSettings_);
}

std::unique_ptr<StateInputConstraint> AdaptivePlannerRobotInterface::getFrictionConeConstraint(
    size_t contactPointIndex, scalar_t frictionCoefficient) {
  return std::make_unique<AdaptiveFrictionConeConstraint>(
      *referenceManagerPtr_, FrictionConeConstraint::Config(frictionCoefficient), contactPointIndex, centroidalModelInfo_);
}

}  // namespace wolf_planner

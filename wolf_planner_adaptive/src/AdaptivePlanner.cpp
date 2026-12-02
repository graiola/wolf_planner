/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#include <pinocchio/fwd.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <ocs2_sqp/SqpMpc.h>
#include "wolf_planner_adaptive/AdaptivePlanner.h"
#include "wolf_planner_adaptive/AdaptivePlannerRobotInterface.h"
#include "wolf_planner_adaptive/AdaptivePlannerReferenceManager.h"
#include "wolf_planner_adaptive/synchronized_module/TerrainEstimationReceiver.h"
#include "wolf_planner_adaptive/synchronized_module/ContactForcesReceiver.h"
#include "wolf_planner_adaptive/synchronized_module/OdomReceiver.h"
#include "wolf_planner_interface/ros2/Parameters.h"

namespace wolf_planner {
void AdaptivePlanner::setupLeggedInterface(const std::string& taskFile, const std::string& urdfFile,
    const std::string& referenceFile, bool verbose) {
  const bool hardFriction = parameter(nodeHandle_, "hard_friction_constraint", false);
  leggedInterface_ = std::make_shared<AdaptivePlannerRobotInterface>(taskFile, urdfFile, referenceFile, hardFriction);
  leggedInterface_->setModelCacheNamespace(modelCacheNodeIdentity(nodeHandle_),
      parameter(nodeHandle_, "codegen_cache_directory", std::string{}));
  leggedInterface_->setupOptimalControlProblem(taskFile, urdfFile, referenceFile, verbose);
  mpc_ = std::make_shared<ocs2::SqpMpc>(leggedInterface_->mpcSettings(), leggedInterface_->sqpSettings(),
      leggedInterface_->getOptimalControlProblem(), leggedInterface_->getInitializer());
}

void AdaptivePlanner::setupSynchronizedModules() {
  const auto reference = std::dynamic_pointer_cast<AdaptivePlannerReferenceManager>(leggedInterface_->getLeggedReferenceManagerPtr());
  if (!reference) throw std::logic_error("AdaptivePlanner requires its adaptive reference manager");
  reference->addSensorModule(std::make_shared<TerrainEstimationReceiver>(
      nodeHandle_, reference->getTerrainEstimator(), getWorldFrame()));
  reference->addSensorModule(std::make_shared<ContactForcesReceiver>(
      nodeHandle_, reference->getContactForcesEstimator(),
      leggedInterface_->modelSettings().contactNames3DoF, getWorldFrame()));
  reference->addSensorModule(std::make_shared<OdomReceiver>(
      nodeHandle_, reference->getOdomEstimator(), getWorldFrame()));
}
}  // namespace wolf_planner
PLUGINLIB_EXPORT_CLASS(wolf_planner::AdaptivePlanner, wolf_planner::PlannerInterface)

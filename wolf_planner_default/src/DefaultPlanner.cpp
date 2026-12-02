/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#include <pinocchio/fwd.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <ocs2_sqp/SqpMpc.h>
#include "wolf_planner_default/DefaultPlanner.h"
#include "wolf_planner_interface/ros2/Parameters.h"

namespace wolf_planner {
void DefaultPlanner::setupLeggedInterface(const std::string& taskFile, const std::string& urdfFile,
    const std::string& referenceFile, bool verbose) {
  // Preserve the shipped soft-constraint tuning while separating it from verbosity.
  const bool hardFriction = parameter(nodeHandle_, "hard_friction_constraint", false);
  leggedInterface_ = std::make_shared<LeggedInterface>(taskFile, urdfFile, referenceFile, hardFriction);
  leggedInterface_->setModelCacheNamespace(modelCacheNodeIdentity(nodeHandle_),
      parameter(nodeHandle_, "codegen_cache_directory", std::string{}));
  leggedInterface_->setupOptimalControlProblem(taskFile, urdfFile, referenceFile, verbose);
  mpc_ = std::make_shared<ocs2::SqpMpc>(leggedInterface_->mpcSettings(), leggedInterface_->sqpSettings(),
      leggedInterface_->getOptimalControlProblem(), leggedInterface_->getInitializer());
}
}  // namespace wolf_planner
PLUGINLIB_EXPORT_CLASS(wolf_planner::DefaultPlanner, wolf_planner::PlannerInterface)

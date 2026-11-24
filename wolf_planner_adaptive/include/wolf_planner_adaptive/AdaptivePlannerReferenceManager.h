/*
 * SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */

#pragma once

#include <ocs2_core/thread_support/Synchronized.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>

#include <ocs2_legged_robot/gait/GaitSchedule.h>
#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>

#include <ocs2_centroidal_model/CentroidalModelInfo.h>

#include <wolf_planner_interface/SwingTrajectoryPlanner.h>
#include <wolf_planner_interface/LeggedReferenceManager.h>

#include "wolf_planner_adaptive/TerrainEstimator.h"
#include "wolf_planner_adaptive/ContactForcesEstimator.h"
#include "wolf_planner_adaptive/OdomEstimator.h"
#include "wolf_planner_adaptive/StepReflex.h"

namespace ocs2 {
namespace legged_robot {

/**
 * Manages the ModeSchedule and the TargetTrajectories for switched model.
 * Implements reflex-based step height adaptation with smoothing.
 */
class AdaptivePlannerReferenceManager : public LeggedReferenceManager {
 public:
  AdaptivePlannerReferenceManager(CentroidalModelInfo info,
                                  std::shared_ptr<GaitSchedule> gaitSchedulePtr,
                                  std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPtr,
                                  std::shared_ptr<TerrainEstimator> terrainEstimator,
                                  std::shared_ptr<ContactForcesEstimator> contactForcesEstimator,
                                  std::shared_ptr<OdomEstimator> odomEstimatorPtr,
                                  scalar_t comHeight,
                                  scalar_t stepReflexHeight,
                                  scalar_t forceThreshold);

  ~AdaptivePlannerReferenceManager() override = default;

  /** Register during setup; sensor buffers are applied before references are built. */
  void addSensorModule(std::shared_ptr<SolverSynchronizedModule> module);

  void preSolverRun(scalar_t initTime, scalar_t finalTime, const vector_t& initState) override;

  const std::shared_ptr<TerrainEstimator>& getTerrainEstimator() { return terrainEstimatorPtr_; }
  const std::shared_ptr<ContactForcesEstimator>& getContactForcesEstimator() { return contactForcesEstimatorPtr_; }
  const std::shared_ptr<OdomEstimator>& getOdomEstimator() { return odomEstimatorPtr_; }

 protected:
  void modifyReferences(scalar_t initTime, scalar_t finalTime, const vector_t& initState,
                        TargetTrajectories& targetTrajectories, ModeSchedule& modeSchedule) override;

  void updateSwingTrajectoryPlanner(const ModeSchedule& modeSchedule);

  /** Adjust base pose height and orientation to match terrain */
  void adjustBasePoseToTerrain(vector_t& state) const;

  /** Update reflexes from the current measurement once per solve. */
  void detectReflexes(scalar_t time);

  // Members
  std::shared_ptr<TerrainEstimator> terrainEstimatorPtr_;
  std::shared_ptr<ContactForcesEstimator> contactForcesEstimatorPtr_;
  std::shared_ptr<OdomEstimator> odomEstimatorPtr_;

  scalar_t comHeight_;        // Nominal center of mass height
  scalar_t forceThreshold_;   // Force magnitude threshold for triggering reflex
  scalar_t stepReflexHeight_; // Height increment per reflex trigger

  std::array<wolf_planner::StepReflex, 4> stepReflexes_;
  std::vector<std::shared_ptr<SolverSynchronizedModule>> sensorModules_;

};

}  // namespace legged_robot
}  // namespace ocs2

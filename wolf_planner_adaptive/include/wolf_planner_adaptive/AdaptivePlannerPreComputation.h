/*
 * SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */

#pragma once

#include <memory>
#include <string>

#include "wolf_planner_interface/LeggedRobotPreComputation.h"
#include "wolf_planner_interface/constraint/EndEffectorLinearConstraint.h"
#include "wolf_planner_interface/SwingTrajectoryPlanner.h"

#include "wolf_planner_adaptive/TerrainEstimator.h"


namespace ocs2 {
namespace legged_robot {

/** Callback for caching and reference update */
class AdaptivePlannerPreComputation : public LeggedRobotPreComputation {
 public:
  AdaptivePlannerPreComputation(PinocchioInterface pinocchioInterface, CentroidalModelInfo info,
                            const SwingTrajectoryPlanner& swingTrajectoryPlanner,
                            const TerrainEstimator& terrainEstimator,
                            ModelSettings settings);
  ~AdaptivePlannerPreComputation() override = default;

  AdaptivePlannerPreComputation* clone() const override { return new AdaptivePlannerPreComputation(*this); }

  void request(RequestSet request, scalar_t t, const vector_t& x, const vector_t& u) override;

  /** Rotation of world-frame force vectors into the current terrain frame. */
  const matrix3_t& getWorldToTerrainRotation() const { return worldToTerrain_; }

  AdaptivePlannerPreComputation(const AdaptivePlannerPreComputation& other);

 protected:

  const TerrainEstimator* terrainEstimatorPtr_;

  matrix3_t worldToTerrain_ = matrix3_t::Identity();
};

}  // namespace legged_robot
}  // namespace ocs2

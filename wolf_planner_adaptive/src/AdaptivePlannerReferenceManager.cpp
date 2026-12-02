/*
 * SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */

#include "wolf_planner_adaptive/AdaptivePlannerReferenceManager.h"

#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>
#include <stdexcept>

namespace ocs2 {
namespace legged_robot {

namespace {
constexpr scalar_t kAngleThresholdLower = -120.0 * M_PI / 180.0;
constexpr scalar_t kAngleThresholdUpper = 140.0 * M_PI / 180.0;

scalar_t computeMaxStepHeight(int reflexCount, scalar_t baseHeight, scalar_t stepReflexHeight, scalar_t comHeight) {
  if (reflexCount > 0) {
    return baseHeight + std::min(reflexCount * stepReflexHeight, comHeight / 2.5);
  }
  return baseHeight;
}
}  // anonymous namespace

AdaptivePlannerReferenceManager::AdaptivePlannerReferenceManager(CentroidalModelInfo info,
                                                                 std::shared_ptr<GaitSchedule> gaitSchedulePtr,
                                                                 std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPtr,
                                                                 std::shared_ptr<TerrainEstimator> terrainEstimatorPtr,
                                                                 std::shared_ptr<ContactForcesEstimator> contactForcesEstimatorPtr,
                                                                 std::shared_ptr<OdomEstimator> odomEstimatorPtr,
                                                                 scalar_t comHeight,
                                                                 scalar_t stepReflexHeight,
                                                                 scalar_t forceThreshold)
    : LeggedReferenceManager(info, gaitSchedulePtr, swingTrajectoryPtr),
      terrainEstimatorPtr_(std::move(terrainEstimatorPtr)),
      contactForcesEstimatorPtr_(std::move(contactForcesEstimatorPtr)),
      odomEstimatorPtr_(std::move(odomEstimatorPtr)),
      comHeight_(comHeight),
      forceThreshold_(forceThreshold),
      stepReflexHeight_(stepReflexHeight) {

}

void AdaptivePlannerReferenceManager::addSensorModule(std::shared_ptr<SolverSynchronizedModule> module) {
  if (!module) throw std::invalid_argument("Adaptive sensor module must not be null");
  sensorModules_.push_back(std::move(module));
}

void AdaptivePlannerReferenceManager::preSolverRun(scalar_t initTime, scalar_t finalTime, const vector_t& initState) {
  // OCS2's ordinary synchronized modules run after the reference manager.
  // Apply measurements here so base targets, swing splines and friction cones
  // all use one terrain snapshot throughout this solve.
  for (const auto& module : sensorModules_) module->preSolverRun(initTime, finalTime, initState, *this);
  LeggedReferenceManager::preSolverRun(initTime, finalTime, initState);
}

void AdaptivePlannerReferenceManager::modifyReferences(scalar_t initTime, scalar_t finalTime,
                                                       const vector_t& /*initState*/,
                                                       TargetTrajectories& targetTrajectories,
                                                       ModeSchedule& modeSchedule) {
  const auto timeHorizon = finalTime - initTime;
  modeSchedule = gaitSchedulePtr_->getModeSchedule(initTime - timeHorizon, finalTime + timeHorizon);

  TargetTrajectories newTargetTrajectories;
  const size_t nodeNum = targetTrajectories.timeTrajectory.size();
  newTargetTrajectories.timeTrajectory.reserve(nodeNum);
  newTargetTrajectories.stateTrajectory.reserve(nodeNum);
  newTargetTrajectories.inputTrajectory.reserve(nodeNum);
  // A sensor sample describes the current contact state, not every future
  // knot of the target horizon. Evaluate one reflex update per solve.
  detectReflexes(initTime);

  for (size_t i = 0; i < nodeNum; ++i) {
    scalar_t time = targetTrajectories.timeTrajectory[i];
    vector_t state = targetTrajectories.getDesiredState(time);
    vector_t input = targetTrajectories.getDesiredInput(time);

    adjustBasePoseToTerrain(state);

    newTargetTrajectories.timeTrajectory.push_back(time);
    newTargetTrajectories.stateTrajectory.push_back(state);
    newTargetTrajectories.inputTrajectory.push_back(input);

  }

  targetTrajectories = std::move(newTargetTrajectories);

  // Reflexes alter swing height; contact timing remains the commanded gait.
  updateSwingTrajectoryPlanner(modeSchedule);
}

void AdaptivePlannerReferenceManager::adjustBasePoseToTerrain(vector_t& state) const {
  const vector_t pose = centroidal_model::getBasePose(state, info_);
  centroidal_model::getBasePose(state, info_) = terrainEstimatorPtr_->alignBasePose(pose, comHeight_);
}

void AdaptivePlannerReferenceManager::detectReflexes(scalar_t time) {
  for (size_t leg = 0; leg < info_.numThreeDofContacts; ++leg) {
    const Eigen::Vector3d footForce = contactForcesEstimatorPtr_->getContactForces()[leg];
    const Eigen::Vector3d baseLinearVel = odomEstimatorPtr_->getBaseLinearVelocity();
    // Reflex direction lies in the ground plane. A vertical-only velocity
    // must not produce a zero cross product and NaNs in the rotation.
    Eigen::Vector3d direction(baseLinearVel.x(), baseLinearVel.y(), 0.0);
    if (direction.norm() > 1e-3) direction.normalize();
    else direction = Eigen::Vector3d::UnitX();
    Eigen::Matrix3d swingRotation;
    swingRotation.col(2) = Eigen::Vector3d::UnitZ();
    swingRotation.col(1) = swingRotation.col(2).cross(direction).normalized();
    swingRotation.col(0) = swingRotation.col(1).cross(swingRotation.col(2));

    Eigen::Vector3d contactForceRotated = swingRotation.transpose() * footForce;

    double angle = std::atan2(contactForceRotated.z(), contactForceRotated.x());
    bool forceInsideLimits = angle < kAngleThresholdLower || angle > kAngleThresholdUpper;

    double forceNormXZ = std::hypot(contactForceRotated.x(), contactForceRotated.z());
    bool impact = forceInsideLimits && forceNormXZ > forceThreshold_;

    stepReflexes_[leg].update(impact, time);
  }
}

void AdaptivePlannerReferenceManager::updateSwingTrajectoryPlanner(const ModeSchedule& modeSchedule) {
  feet_array_t<scalar_array_t> liftOffHeightSequence, touchDownHeightSequence, maxHeightSequence;

  // The adaptive constraint projects velocity and position onto the terrain
  // normal. Its spline must use the same coordinate s = n.dot(p), not world Z.
  // Every point on the plane has s = n.dot(center), independent of foot XY.
  const scalar_t planeOffset = terrainEstimatorPtr_->getTerrainNormal().dot(
      terrainEstimatorPtr_->getTerrainCenter());
  for (size_t leg = 0; leg < info_.numThreeDofContacts; ++leg) {
    scalar_array_t liftOffHeights(modeSchedule.modeSequence.size());
    scalar_array_t touchDownHeights(modeSchedule.modeSequence.size());
    scalar_array_t maxHeights(modeSchedule.modeSequence.size());

    for (size_t i = 0; i < modeSchedule.modeSequence.size(); ++i) {
      liftOffHeights[i] = planeOffset;
      touchDownHeights[i] = planeOffset;
      maxHeights[i] = computeMaxStepHeight(stepReflexes_[leg].count(), liftOffHeights[i], stepReflexHeight_, comHeight_);
    }

    liftOffHeightSequence[leg] = liftOffHeights;
    touchDownHeightSequence[leg] = touchDownHeights;
    maxHeightSequence[leg] = maxHeights;
  }

  swingTrajectoryPtr_->update(modeSchedule, liftOffHeightSequence, touchDownHeightSequence, maxHeightSequence);

}

}  // namespace legged_robot
}  // namespace ocs2

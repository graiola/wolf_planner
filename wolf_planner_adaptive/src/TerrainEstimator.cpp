/*
 * SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */

#include "wolf_planner_adaptive/TerrainEstimator.h"
#include "wolf_planner_adaptive/SensorValidation.h"

#include <iostream>


namespace ocs2 {
namespace legged_robot {

TerrainEstimator::TerrainEstimator()
  :terrainNormal_(0.0,0.0,1.0), terrainCenter_(vector3_t::Zero())
{
}

void TerrainEstimator::update()
{
 // TODO
}

const vector3_t& TerrainEstimator::getTerrainNormal() const
{
  return terrainNormal_;
}

const vector3_t& TerrainEstimator::getTerrainCenter() const
{
  return terrainCenter_;
}

void TerrainEstimator::setTerrainNormal(const vector3_t& terrainNormal)
{
  terrainNormal_ = wolf_planner::validatedTerrainNormal(terrainNormal);
}

void TerrainEstimator::setTerrainCenter(const vector3_t& terrainCenter)
{
  if (!terrainCenter.allFinite()) {
    throw std::invalid_argument("Terrain center must be finite");
  }
  terrainCenter_ = terrainCenter;
}

scalar_t TerrainEstimator::getTerrainHeightAt(scalar_t x, scalar_t y) const
{
  const auto normal = getTerrainNormal();
  const auto center = getTerrainCenter();

  return center.z() - (normal.x() * (x - center.x()) + normal.y() * (y - center.y())) / normal.z();
}


vector_t TerrainEstimator::alignBasePose(const vector_t& pose, scalar_t clearance) const
{
  if (pose.size() != 6 || !pose.allFinite() || !std::isfinite(clearance) || clearance <= 0.0) {
    throw std::invalid_argument("Terrain alignment requires a finite base pose and positive clearance");
  }
  vector_t aligned = pose;
  const auto normal = getTerrainNormal();
  const matrix3_t yawRotation = Eigen::AngleAxisd(pose(3), vector3_t::UnitZ()).toRotationMatrix();
  const vector3_t localNormal = yawRotation.transpose() * normal;
  aligned(4) = std::atan2(localNormal.x(), localNormal.z());
  aligned(5) = -std::atan2(localNormal.y(), std::hypot(localNormal.x(), localNormal.z()));
  aligned(2) = getTerrainHeightAt(pose(0), pose(1)) + clearance / normal.z();
  return aligned;
}

}  // namespace legged_robot
}  // namespace ocs2

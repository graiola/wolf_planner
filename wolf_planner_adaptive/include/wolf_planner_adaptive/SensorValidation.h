/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

namespace wolf_planner {

// Resolve complete named samples before handing them to the solver. Additional
// arm contacts may be present, but duplicate or missing leg names are ambiguous.
inline std::vector<std::size_t> contactPermutation(
    const std::vector<std::string>& received, const std::vector<std::string>& expected) {
  if (expected.size() != 4) {
    throw std::invalid_argument("Expected four leg contacts in LF, LH, RF, RH order");
  }
  const std::unordered_set<std::string> unique(received.begin(), received.end());
  const std::unordered_set<std::string> expectedUnique(expected.begin(), expected.end());
  if (unique.size() != received.size() || expectedUnique.size() != expected.size() ||
      unique.count("") || expectedUnique.count("")) {
    throw std::invalid_argument("Contact names must be nonempty and unique");
  }
  std::vector<std::size_t> indices;
  indices.reserve(expected.size());
  for (const auto& name : expected) {
    const auto it = std::find(received.begin(), received.end(), name);
    if (it == received.end()) {
      throw std::invalid_argument("Missing contact: " + name);
    }
    indices.push_back(static_cast<std::size_t>(it - received.begin()));
  }
  return indices;
}

inline Eigen::Vector3d validatedTerrainNormal(const Eigen::Vector3d& normal) {
  if (!normal.allFinite() || normal.norm() < 1e-9) {
    throw std::invalid_argument("Terrain normal must be finite and nonzero");
  }
  const Eigen::Vector3d unit = normal.normalized();
  // Height(x,y) divides by normal.z(); vertical or downward-facing planes
  // are not a supported support surface for this quadruped planner.
  if (unit.z() < 0.1) {
    throw std::invalid_argument("Terrain normal must describe an upward-facing support plane");
  }
  return unit;
}

inline Eigen::Vector3d rotateOdometryVelocity(
    const Eigen::Quaterniond& orientation, const Eigen::Vector3d& childVelocity) {
  if (!orientation.coeffs().allFinite() || orientation.norm() < 1e-9 ||
      !childVelocity.allFinite()) {
    throw std::invalid_argument("Odometry orientation and velocity must be finite");
  }
  // nav_msgs/Odometry twists are expressed in child_frame_id. Rotate vectors
  // to header.frame_id; never apply a pose translation to a velocity vector.
  return orientation.normalized() * childVelocity;
}

}  // namespace wolf_planner

// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <stdexcept>
#include <string>
#include <vector>

#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <ocs2_centroidal_model/CentroidalModelInfo.h>
#include <ocs2_oc/oc_data/PrimalSolution.h>

namespace wolf_planner {

inline constexpr char spotKinovaProfile[] = "spot_kinova_v1";
inline constexpr char spotKinovaTool[] = "kinova_end_effector";
inline constexpr std::array<const char*, 4> spotKinovaArmJoints{
    "kinova_joint_1", "kinova_joint_2", "kinova_joint_3", "kinova_joint_4"};

/** Build the full floating-base model using scalar coordinates for the arm. */
ocs2::PinocchioInterface createSpotKinovaModel(const std::string& urdfFile,
                                             const std::vector<std::string>& jointNames);

/** Compute required effort at the four arm joints for a whole-body sample. */
Eigen::Vector4d spotKinovaArmEffort(ocs2::PinocchioInterface& interface, const ocs2::vector_t& configuration,
                                   const ocs2::vector_t& velocity, const ocs2::vector_t& acceleration,
                                   const std::vector<std::string>& footNames,
                                   const std::array<Eigen::Vector3d, 4>& worldForces);

class InfeasibleSpotKinovaPolicy : public std::invalid_argument {
 public:
  using std::invalid_argument::invalid_argument;
};

/** Check actuator bounds and inverse dynamics effort along a sampled policy. */
void validateSpotKinovaPolicy(ocs2::PinocchioInterface& interface, const ocs2::CentroidalModelInfo& info,
                             const std::vector<std::string>& footNames, const ocs2::PrimalSolution& policy);

}  // namespace wolf_planner

// SPDX-License-Identifier: BSD-3-Clause

#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/model.hpp>

#include "wolf_planner_interface/SpotKinovaModel.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>

#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_pinocchio_interface/urdf.h>
#include <urdf_parser/urdf_parser.h>

namespace wolf_planner {

ocs2::PinocchioInterface createSpotKinovaModel(const std::string& urdfFile,
                                             const std::vector<std::string>& jointNames) {
  const std::set<std::string> actuated(jointNames.begin(), jointNames.end());
  if (jointNames.size() != 16 || actuated.size() != jointNames.size()) {
    throw std::invalid_argument("spot_kinova_v1 requires sixteen unique actuator names");
  }

  auto tree = urdf::parseURDFFile(urdfFile);
  if (!tree) throw std::invalid_argument("Could not parse Spot+Kinova model " + urdfFile);

  for (const auto& [name, joint] : tree->joints_) {
    if (joint->type != urdf::Joint::FIXED && !actuated.count(name)) {
      throw std::invalid_argument("Unexpected movable joint in Spot+Kinova model: " + name);
    }
  }

  for (std::size_t index = 0; index < spotKinovaArmJoints.size(); ++index) {
    const std::string name = spotKinovaArmJoints[index];
    const auto joint = tree->getJoint(name);
    const bool wraps = index == 0 || index == 3;
    const auto type = wraps ? urdf::Joint::CONTINUOUS : urdf::Joint::REVOLUTE;
    if (!actuated.count(name) || !joint || joint->type != type || !joint->limits ||
        !std::isfinite(joint->limits->velocity) || joint->limits->velocity <= 0.0 ||
        !std::isfinite(joint->limits->effort) || joint->limits->effort <= 0.0) {
      throw std::invalid_argument("Invalid Spot+Kinova joint type or limits for " + name);
    }
    if (wraps) {
      auto& scalarJoint = tree->joints_.at(name);
      scalarJoint->type = urdf::Joint::REVOLUTE;
      scalarJoint->limits->lower = -std::numeric_limits<double>::infinity();
      scalarJoint->limits->upper = std::numeric_limits<double>::infinity();
    }
  }

  // Match the centroidal backend's six Euler-coordinate floating base.
  pinocchio::JointModelComposite base(2);
  base.addJoint(pinocchio::JointModelTranslation());
  base.addJoint(pinocchio::JointModelSphericalZYX());
  auto interface = ocs2::getPinocchioInterfaceFromUrdfModel(tree, base);
  const auto& model = interface.getModel();
  if (model.nq != 22 || model.nv != 22 || !model.existBodyName(spotKinovaTool)) {
    throw std::invalid_argument("Unexpected floating-base or tool model for spot_kinova_v1");
  }

  std::vector<std::string> coordinates(jointNames.size());
  for (pinocchio::JointIndex joint = 1; joint < model.njoints; ++joint) {
    const auto& coordinate = model.joints[joint];
    if (coordinate.idx_q() < 6) continue;
    if (coordinate.nq() != 1 || coordinate.nv() != 1) {
      throw std::invalid_argument("Non-scalar actuator in Spot+Kinova model: " + model.names[joint]);
    }
    coordinates.at(coordinate.idx_q() - 6) = model.names[joint];
  }
  if (coordinates != jointNames) {
    throw std::invalid_argument("Spot+Kinova actuators must follow Pinocchio coordinate order");
  }
  return interface;
}

Eigen::Vector4d spotKinovaArmEffort(ocs2::PinocchioInterface& interface, const ocs2::vector_t& configuration,
                                   const ocs2::vector_t& velocity, const ocs2::vector_t& acceleration,
                                   const std::vector<std::string>& footNames,
                                   const std::array<Eigen::Vector3d, 4>& worldForces) {
  const auto& model = interface.getModel();
  auto& data = interface.getData();
  if (configuration.size() != model.nq || velocity.size() != model.nv ||
      acceleration.size() != model.nv || footNames.size() != worldForces.size()) {
    throw std::invalid_argument("Invalid dimensions for the Spot+Kinova inverse dynamics sample");
  }
  pinocchio::framesForwardKinematics(model, data, configuration);
  pinocchio::container::aligned_vector<pinocchio::Force> externalForces(model.njoints, pinocchio::Force::Zero());
  for (std::size_t foot = 0; foot < footNames.size(); ++foot) {
    const auto frame = model.getBodyId(footNames[foot]);
    const auto parent = model.frames.at(frame).parent;
    const auto& jointPose = data.oMi[parent];
    const Eigen::Vector3d lever = data.oMf[frame].translation() - jointPose.translation();
    const auto worldToJoint = jointPose.rotation().transpose();
    externalForces[parent] += pinocchio::Force(worldToJoint * worldForces[foot],
                                              worldToJoint * lever.cross(worldForces[foot]));
  }
  const auto& torque = pinocchio::rnea(model, data, configuration, velocity, acceleration, externalForces);
  Eigen::Vector4d armEffort;
  for (std::size_t i = 0; i < spotKinovaArmJoints.size(); ++i) {
    armEffort[i] = torque[model.joints[model.getJointId(spotKinovaArmJoints[i])].idx_v()];
  }
  return armEffort;
}

void validateSpotKinovaPolicy(ocs2::PinocchioInterface& interface, const ocs2::CentroidalModelInfo& info,
                             const std::vector<std::string>& footNames, const ocs2::PrimalSolution& policy) {
  const auto& model = interface.getModel();
  const auto& times = policy.timeTrajectory_;
  if (times.size() < 2 || times.front() >= times.back() || times.size() != policy.stateTrajectory_.size() ||
      times.size() != policy.inputTrajectory_.size()) {
    throw std::invalid_argument("Incomplete Spot+Kinova policy horizon");
  }
  ocs2::CentroidalModelPinocchioMapping mapping(info);
  mapping.setPinocchioInterface(interface);
  std::vector<ocs2::vector_t> configurations, velocities;
  configurations.reserve(times.size());
  velocities.reserve(times.size());
  for (std::size_t sample = 0; sample < times.size(); ++sample) {
    const auto& state = policy.stateTrajectory_[sample];
    const auto& input = policy.inputTrajectory_[sample];
    if (!std::isfinite(times[sample]) || (sample > 0 && times[sample] < times[sample - 1]) ||
        state.size() != info.stateDim || input.size() != info.inputDim ||
        !state.allFinite() || !input.allFinite()) {
      throw std::invalid_argument("Invalid sample in Spot+Kinova policy");
    }
    configurations.emplace_back(mapping.getPinocchioJointPosition(state));
    ocs2::updateCentroidalDynamics(interface, info, configurations.back());
    velocities.emplace_back(mapping.getPinocchioJointVelocity(state, input));
    if (!velocities.back().allFinite()) throw std::invalid_argument("Invalid Spot+Kinova policy velocity");
    for (const auto* name : spotKinovaArmJoints) {
      const auto& joint = model.joints[model.getJointId(name)];
      const double position = configurations.back()[joint.idx_q()];
      const double speed = velocities.back()[joint.idx_v()];
      if (position < model.lowerPositionLimit[joint.idx_q()] || position > model.upperPositionLimit[joint.idx_q()] ||
          std::abs(speed) > model.velocityLimit[joint.idx_v()]) {
        throw InfeasibleSpotKinovaPolicy(std::string("Spot+Kinova policy exceeds a position or speed limit for ") + name +
                                    " (position " + std::to_string(position) + ", velocity " + std::to_string(speed) + ")");
      }
    }
  }
  for (std::size_t end = 1; end < times.size(); ++end) {
    const auto start = end - 1;
    // SQP can emit two knots at a support event. The 1 kHz controller can
    // apply that change only across a servo cycle. Check its effort over
    // that cycle using the same joint effort limits as at ordinary knots.
    constexpr double servoPeriod = 0.001;
    const auto interval = std::max(times[end] - times[start], servoPeriod);
    const ocs2::vector_t acceleration = (velocities[end] - velocities[start]) / interval;
    for (const auto sample : {start, end}) {
      std::array<Eigen::Vector3d, 4> forces;
      for (std::size_t foot = 0; foot < forces.size(); ++foot) {
        forces[foot] = policy.inputTrajectory_[sample].segment<3>(3 * foot);
      }
      const auto effort = spotKinovaArmEffort(interface, configurations[sample], velocities[sample],
                                            acceleration, footNames, forces);
      for (std::size_t arm = 0; arm < spotKinovaArmJoints.size(); ++arm) {
        const auto* name = spotKinovaArmJoints[arm];
        const auto index = model.joints[model.getJointId(name)].idx_v();
        if (!std::isfinite(effort[arm])) throw std::invalid_argument("Invalid Spot+Kinova policy effort");
        if (std::abs(effort[arm]) > model.effortLimit[index]) {
          throw InfeasibleSpotKinovaPolicy(std::string("Spot+Kinova policy exceeds the effort limit for ") + name);
        }
      }
    }
  }
}

}  // namespace wolf_planner

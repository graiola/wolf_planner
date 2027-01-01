// SPDX-License-Identifier: BSD-3-Clause

#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include <ocs2_centroidal_model/FactoryFunctions.h>
#include "wolf_planner_interface/SpotKinovaModel.h"

int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::invalid_argument("Provide the expanded Spot+Kinova physical URDF");
    const std::string file = argv[1];
    auto physicalInterface = ocs2::centroidal_model::createPinocchioInterface(file);
    const auto& physical = physicalInterface.getModel();
    auto& physicalData = physicalInterface.getData();
    std::vector<std::string> names(physical.nv - 6);
    for (pinocchio::JointIndex joint = 1; joint < physical.njoints; ++joint) {
      if (physical.joints[joint].idx_v() >= 6) {
        names.at(physical.joints[joint].idx_v() - 6) = physical.names[joint];
      }
    }

    auto scalarInterface = wolf_planner::createSpotKinovaModel(file, names);
    const auto& scalar = scalarInterface.getModel();
    auto& scalarData = scalarInterface.getData();
    if (physical.nq != 24 || physical.nv != 22 || scalar.nq != 22 || scalar.nv != 22) {
      throw std::runtime_error("Wrong physical or scalar model dimensions");
    }
    const auto physicalTool = physical.getBodyId(wolf_planner::spotKinovaTool);
    const auto scalarTool = scalar.getBodyId(wolf_planner::spotKinovaTool);
    for (int sample = 0; sample < 32; ++sample) {
      Eigen::VectorXd angles = Eigen::VectorXd::Zero(scalar.nq);
      Eigen::VectorXd wrapped = pinocchio::neutral(physical);
      for (pinocchio::JointIndex joint = 1; joint < scalar.njoints; ++joint) {
        const auto& open = scalar.joints[joint];
        const auto& closed = physical.joints[joint];
        for (int axis = 0; axis < open.nq(); ++axis) {
          const auto coordinate = open.idx_q() + axis;
          const double wave = std::sin(0.7 * sample + joint + axis);
          const double lower = scalar.lowerPositionLimit[coordinate];
          const double upper = scalar.upperPositionLimit[coordinate];
          angles[coordinate] = coordinate >= 6 && std::isfinite(lower) && std::isfinite(upper)
                                   ? lower + (0.5 + 0.3 * wave) * (upper - lower)
                                   : 0.3 * wave;
        }
        if (closed.nq() == 2) {
          const double angle = angles[open.idx_q()];
          wrapped.segment<2>(closed.idx_q()) << std::cos(angle), std::sin(angle);
        } else {
          wrapped.segment(closed.idx_q(), closed.nq()) = angles.segment(open.idx_q(), open.nq());
        }
      }
      pinocchio::framesForwardKinematics(physical, physicalData, wrapped);
      pinocchio::framesForwardKinematics(scalar, scalarData, angles);
      if (!physicalData.oMf[physicalTool].isApprox(scalarData.oMf[scalarTool], 1e-12)) {
        throw std::runtime_error("Tool transform changed under scalar joint representation");
      }
      const auto physicalMap = pinocchio::computeCentroidalMap(physical, physicalData, wrapped);
      const auto scalarMap = pinocchio::computeCentroidalMap(scalar, scalarData, angles);
      if (!physicalMap.isApprox(scalarMap, 1e-12)) {
        throw std::runtime_error("Centroidal map changed under scalar joint representation");
      }
    }
    const auto shoulder = scalar.joints[scalar.getJointId("kinova_joint_2")].idx_v();
    if (scalarData.Ag.col(shoulder).norm() < 1e-3) {
      throw std::runtime_error("Shoulder velocity produced no centroidal momentum");
    }
    const std::vector<std::string> feet{"lf_foot", "lh_foot", "rf_foot", "rh_foot"};
    std::array<Eigen::Vector3d, 4> noContact;
    noContact.fill(Eigen::Vector3d::Zero());
    const Eigen::VectorXd home = pinocchio::neutral(scalar);
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(scalar.nv);
    Eigen::VectorXd acceleration = zero;
    acceleration[shoulder] = 0.7;
    const auto gravity = wolf_planner::spotKinovaArmEffort(scalarInterface, home, zero, zero, feet, noContact);
    const auto moving = wolf_planner::spotKinovaArmEffort(scalarInterface, home, zero, acceleration, feet, noContact);
    if (!gravity.allFinite() || !moving.allFinite() || std::abs(moving[1] - gravity[1]) < 1e-3) {
      throw std::runtime_error("Shoulder acceleration did not change the required inverse dynamics effort");
    }
    ocs2::vector_t nominalJoints = home.tail(16);
    for (Eigen::Index i = 0; i < nominalJoints.size(); ++i) {
      const auto lower = scalar.lowerPositionLimit[6 + i];
      const auto upper = scalar.upperPositionLimit[6 + i];
      if (std::isfinite(lower) && std::isfinite(upper)) nominalJoints[i] = 0.5 * (lower + upper);
    }
    const auto info = ocs2::centroidal_model::createCentroidalModelInfo(
        scalarInterface, ocs2::CentroidalModelType::FullCentroidalDynamics, nominalJoints, feet, {});
    ocs2::PrimalSolution policy;
    const auto stationary = ocs2::vector_t::Zero(28);
    auto state = ocs2::vector_t(stationary);
    state.tail(16) = nominalJoints;
    policy.timeTrajectory_ = {0.0, 0.02, 0.02, 0.04};
    policy.stateTrajectory_ = {state, state, state, state};
    policy.inputTrajectory_ = {stationary, stationary, stationary, stationary};
    const auto velocityIndex = 12 + shoulder - 6;
    policy.inputTrajectory_[2][velocityIndex] = 1e-4;
    policy.inputTrajectory_[3][velocityIndex] = 1e-4;
    wolf_planner::validateSpotKinovaPolicy(scalarInterface, info, feet, policy);
    policy.inputTrajectory_[2][velocityIndex] = 0.95 * scalar.velocityLimit[shoulder];
    bool rejectedEffort = false;
    try {
      wolf_planner::validateSpotKinovaPolicy(scalarInterface, info, feet, policy);
    } catch (const std::invalid_argument& error) {
      rejectedEffort = std::string(error.what()).find("effort limit") != std::string::npos;
    }
    if (!rejectedEffort) throw std::runtime_error("The policy accepted an excessive arm effort at an event");
    const auto rejectsNames = [&](const auto& invalidNames, const char* message) {
      try {
        wolf_planner::createSpotKinovaModel(file, invalidNames);
      } catch (const std::invalid_argument&) {
        return;
      }
      throw std::runtime_error(message);
    };
    auto invalidNames = names;
    std::swap(invalidNames[0], invalidNames[1]);
    rejectsNames(invalidNames, "Spot+Kinova accepted a swapped actuator order");
    invalidNames = names;
    invalidNames[0] = invalidNames[1];
    rejectsNames(invalidNames, "Spot+Kinova accepted a duplicate actuator");
    invalidNames = names;
    invalidNames.pop_back();
    rejectsNames(invalidNames, "Spot+Kinova accepted a missing actuator");
    std::cout << "Spot+Kinova tool transform, momentum map and coordinate guard passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}

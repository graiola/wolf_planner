// SPDX-License-Identifier: BSD-3-Clause
// Build a real checked-in Wolf robot and compare generated dynamics derivatives
// against central finite differences. No ROS, visualization or mesh assets needed.
#include <pinocchio/fwd.hpp>
#include <pinocchio/multibody/model.hpp>

#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unistd.h>

#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_legged_robot/dynamics/LeggedRobotDynamicsAD.h>

namespace {
using namespace ocs2;
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
}

int main(int argc, char** argv) {
  try {
    require(argc == 4, "Expected URDF, task.info and reference.info paths");
    auto settings = legged_robot::loadModelSettings(argv[2], "model_settings", false);
    loadData::loadStdVector(argv[2], "model_settings.jointNames", settings.jointNames);
    loadData::loadStdVector(argv[2], "model_settings.contactNames3DoF", settings.contactNames3DoF);
    auto pinocchio = centroidal_model::createPinocchioInterface(argv[1], settings.jointNames);
    const auto joints = centroidal_model::loadDefaultJointState(pinocchio.getModel().nq - 6, argv[3]);
    const auto info = centroidal_model::createCentroidalModelInfo(
        pinocchio, centroidal_model::loadCentroidalType(argv[2]), joints,
        settings.contactNames3DoF, settings.contactNames6DoF);
    require(info.actuatedDofNum == 12 && info.numThreeDofContacts == 4, "Go1 model dimensions changed unexpectedly");
    require(info.robotMass > 0 && std::isfinite(info.robotMass), "Invalid robot mass");

    const auto folder = std::filesystem::temp_directory_path() / ("wolf_mpc_robot_test_" + std::to_string(getpid()));
    struct Cleanup {
      std::filesystem::path path;
      ~Cleanup() { std::error_code error; std::filesystem::remove_all(path, error); }
    } cleanup{folder};
    settings.modelFolderCppAd = folder.string();
    settings.recompileLibrariesCppAd = true;
    settings.verboseCppAd = false;
    legged_robot::LeggedRobotDynamicsAD dynamics(pinocchio, info, "go1_regression", settings);

    vector_t state = vector_t::Zero(info.stateDim);
    centroidal_model::getJointAngles(state, info) = joints;
    centroidal_model::getBasePose(state, info) << 0.1, -0.2, 0.3, 0.1, 0.05, -0.05;
    centroidal_model::getNormalizedMomentum(state, info).setConstant(0.01);
    vector_t input = vector_t::Zero(info.inputDim);
    for (size_t i = 0; i < info.numThreeDofContacts; ++i) {
      centroidal_model::getContactForces(input, i, info) << 0.1 * i, -0.2 * i, info.robotMass * 9.81 / 4;
    }
    centroidal_model::getJointVelocities(input, info).setConstant(0.1);
    PreComputation precomputation;
    const auto flow = dynamics.computeFlowMap(0.0, state, input, precomputation);
    const auto approximation = dynamics.linearApproximation(0.0, state, input, precomputation);
    require(flow.allFinite() && approximation.dfdx.allFinite() && approximation.dfdu.allFinite(), "Non-finite robot dynamics");
    require((flow - approximation.f).norm() < 1e-10, "Linearized and direct dynamics disagree");
    require(std::abs(flow[2]) < 1e-10, "Balanced vertical contact force does not cancel gravity");

    constexpr double epsilon = 1e-6;
    matrix_t stateJacobian(info.stateDim, info.stateDim);
    matrix_t inputJacobian(info.stateDim, info.inputDim);
    for (Eigen::Index j = 0; j < state.size(); ++j) {
      vector_t plus = state, minus = state;
      plus[j] += epsilon; minus[j] -= epsilon;
      stateJacobian.col(j) = (dynamics.computeFlowMap(0.0, plus, input, precomputation)
          - dynamics.computeFlowMap(0.0, minus, input, precomputation)) / (2 * epsilon);
    }
    for (Eigen::Index j = 0; j < input.size(); ++j) {
      vector_t plus = input, minus = input;
      plus[j] += epsilon; minus[j] -= epsilon;
      inputJacobian.col(j) = (dynamics.computeFlowMap(0.0, state, plus, precomputation)
          - dynamics.computeFlowMap(0.0, state, minus, precomputation)) / (2 * epsilon);
    }
    require((stateJacobian - approximation.dfdx).norm() / (1 + stateJacobian.norm()) < 1e-6,
            "Generated state derivative disagrees with finite differences");
    require((inputJacobian - approximation.dfdu).norm() / (1 + inputJacobian.norm()) < 1e-6,
            "Generated input derivative disagrees with finite differences");
    std::cout << "PASS: Go1 URDF/model, 12 joints, 4 contacts, generated centroidal dynamics, gravity balance and state/input derivatives\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}

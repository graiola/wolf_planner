// SPDX-License-Identifier: BSD-3-Clause
// Check original-file collision geometry, then compare generated Wolf dynamics
// derivatives against central differences. No ROS, visualization or mesh assets needed.
#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/multibody/geometry.hpp>
#include <pinocchio/multibody/model.hpp>

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unistd.h>

#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_legged_robot/dynamics/LeggedRobotDynamicsAD.h>
#include <ocs2_pinocchio_interface/urdf.h>
#include <ocs2_self_collision/PinocchioGeometryInterface.h>

namespace {
using namespace ocs2;
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void checkOriginalFileGeometry(const std::filesystem::path& folder) {
  const auto urdfFile = (folder / "reduced_collision.urdf").string();
  std::ofstream fixture(urdfFile);
  fixture << R"(<robot name="reduced_collision">
  <link name="base">
    <collision><origin xyz="2.5 -0.4 0.2"/><geometry><sphere radius="0.2"/></geometry></collision>
  </link>
  <link name="arm"/>
  <joint name="active_joint" type="revolute">
    <parent link="base"/><child link="arm"/>
    <origin xyz="0.3 -0.1 0.2" rpy="0 0 0.25"/><axis xyz="0 0 1"/>
    <limit lower="-2" upper="2" effort="1" velocity="1"/>
  </joint>
  <link name="tip">
    <collision><origin xyz="0.45 0.05 0.1"/><geometry><sphere radius="0.1"/></geometry></collision>
    <collision><origin xyz="-0.15 0.35 -0.05"/><geometry><sphere radius="0.08"/></geometry></collision>
  </link>
  <joint name="locked_joint" type="revolute">
    <parent link="arm"/><child link="tip"/>
    <origin xyz="0.8 0.2 0.1" rpy="0 0 -0.15"/><axis xyz="0 1 0"/>
    <limit lower="-2" upper="2" effort="1" velocity="1"/>
  </joint>
</robot>)";
  fixture.close();
  require(!fixture.fail(), "Could not write collision fixture");

  auto full = getPinocchioInterfaceFromUrdfFile(urdfFile);
  const auto& fullModel = full.getModel();
  require(fullModel.nq == 2, "Collision fixture must contain two revolute coordinates");
  const auto activeJoint = fullModel.getJointId("active_joint");
  const auto lockedJoint = fullModel.getJointId("locked_joint");
  constexpr double lockedAngle = -0.45;
  vector_t lockConfiguration = vector_t::Zero(fullModel.nq);
  lockConfiguration[fullModel.joints[lockedJoint].idx_q()] = lockedAngle;
  const auto reducedModel = pinocchio::buildReducedModel(
      fullModel, std::vector<pinocchio::JointIndex>{lockedJoint}, lockConfiguration);
  require(reducedModel.nq == 1 && !reducedModel.existJointName("locked_joint"), "Collision fixture reduction failed");
  // Deliberately omit a stored URDF tree: geometry now needs only the original
  // file and the reduced model's BODY frames, including the nonzero locked pose.
  PinocchioInterface reduced(reducedModel);
  const std::vector<std::pair<std::string, std::string>> linkPairs{{"base", "tip"}};
  PinocchioGeometryInterface fullGeometry(full, urdfFile, linkPairs);
  PinocchioGeometryInterface reducedGeometry(reduced, urdfFile, linkPairs);
  require(fullGeometry.getNumCollisionPairs() == 2 && reducedGeometry.getNumCollisionPairs() == 2,
          "Named link pair must expand to both tip collision objects");
  const auto& geometryModel = reducedGeometry.getGeometryModel();
  require(geometryModel.geometryObjects.size() == 3, "Collision objects were lost during reduction");
  const auto baseObject = geometryModel.getGeometryId("base_0");
  const auto tipObject = geometryModel.getGeometryId("tip_0");
  require(baseObject < geometryModel.geometryObjects.size() && tipObject < geometryModel.geometryObjects.size(),
          "Expected collision object names are missing");
  const auto reducedActiveJoint = reducedModel.getJointId("active_joint");
  for (const auto& object : geometryModel.geometryObjects) {
    const auto& frame = reducedModel.frames[object.parentFrame];
    require(frame.type == pinocchio::BODY, "Collision object must retain a BODY parent frame");
    if (object.name == "tip_0" || object.name == "tip_1") {
      require(frame.name == "tip" && object.parentJoint == reducedActiveJoint,
              "Locked-link collision object has the wrong parent frame or active joint");
    }
  }
  const std::vector<std::pair<size_t, size_t>> objectPairs{{baseObject, tipObject}};
  PinocchioGeometryInterface indexedGeometry(reduced, urdfFile, objectPairs);
  require(indexedGeometry.getNumCollisionPairs() == 1, "Index-based collision pair was not retained");

  const std::array<Eigen::Vector3d, 2> tipOffsets{{{0.45, 0.05, 0.1}, {-0.15, 0.35, -0.05}}};
  const std::array<double, 2> tipRadii{{0.1, 0.08}};
  for (const double activeAngle : {0.6, -0.35}) {
    vector_t fullQ = lockConfiguration;
    fullQ[fullModel.joints[activeJoint].idx_q()] = activeAngle;
    vector_t reducedQ = vector_t::Zero(reducedModel.nq);
    reducedQ[reducedModel.joints[reducedActiveJoint].idx_q()] = activeAngle;
    pinocchio::forwardKinematics(fullModel, full.getData(), fullQ);
    pinocchio::forwardKinematics(reducedModel, reduced.getData(), reducedQ);

    // Independent rigid-transform/sphere formula, including both joint-origin
    // rotations, the frozen Y-axis joint angle and each local collision offset.
    const Eigen::Matrix3d activeRotation = Eigen::AngleAxisd(0.25 + activeAngle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d lockedRotation = (Eigen::AngleAxisd(-0.15, Eigen::Vector3d::UnitZ()) *
                                           Eigen::AngleAxisd(lockedAngle, Eigen::Vector3d::UnitY())).toRotationMatrix();
    std::array<double, 2> expected;
    for (size_t i = 0; i < expected.size(); ++i) {
      const Eigen::Vector3d center = Eigen::Vector3d(0.3, -0.1, 0.2) +
          activeRotation * (Eigen::Vector3d(0.8, 0.2, 0.1) + lockedRotation * tipOffsets[i]);
      expected[i] = (center - Eigen::Vector3d(2.5, -0.4, 0.2)).norm() - 0.2 - tipRadii[i];
    }
    const auto checkDistances = [&](const PinocchioGeometryInterface& geometry, const PinocchioInterface& model) {
      const auto distances = geometry.computeDistances(model);
      const auto& objects = geometry.getGeometryModel().geometryObjects;
      const auto& pairs = geometry.getGeometryModel().collisionPairs;
      require(distances.size() == pairs.size(), "Collision distance count differs from pair count");
      for (size_t i = 0; i < pairs.size(); ++i) {
        const auto& first = objects[pairs[i].first].name;
        const auto& second = objects[pairs[i].second].name;
        require(first == "base_0" || second == "base_0", "Named pair unexpectedly lost the base link");
        const auto& tip = first == "base_0" ? second : first;
        require(tip == "tip_0" || tip == "tip_1", "Named pair resolved to an unexpected collision object");
        require(std::abs(distances[i].min_distance - expected[tip == "tip_0" ? 0 : 1]) < 1e-9,
                "Original-file collision distance disagrees with analytic reduced-model geometry");
      }
    };
    checkDistances(fullGeometry, full);
    checkDistances(reducedGeometry, reduced);
    checkDistances(indexedGeometry, reduced);
  }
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
    std::filesystem::create_directories(folder);
    checkOriginalFileGeometry(folder);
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
    std::cout << "PASS: original-file full/reduced sphere geometry, named/index pairs, nonzero locked/active joints; "
                 "Go1 URDF/model, 12 joints, 4 contacts, generated centroidal dynamics, gravity balance and state/input derivatives\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}

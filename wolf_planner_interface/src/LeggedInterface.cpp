/*
 * SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */

#include <pinocchio/fwd.hpp>  // forward declarations must be included first.

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/multibody/geometry.hpp>

#include <hpp/fcl/shape/geometric_shapes.h>

#include "wolf_planner_interface/LeggedInterface.h"
#include "wolf_planner_interface/ModelCache.h"
#include "wolf_planner_interface/LeggedRobotPreComputation.h"
#include "wolf_planner_interface/SpotKinovaModel.h"
#include "wolf_planner_interface/constraint/FrictionConeConstraint.h"
#include "wolf_planner_interface/constraint/LeggedSelfCollisionConstraint.h"
#include "wolf_planner_interface/constraint/NormalVelocityConstraintCppAd.h"
#include "wolf_planner_interface/constraint/ZeroForceConstraint.h"
#include "wolf_planner_interface/constraint/ZeroVelocityConstraintCppAd.h"
#include "wolf_planner_interface/cost/LeggedRobotQuadraticTrackingCost.h"
#include "wolf_planner_interface/cost/ToolPositionCost.h"
#include "wolf_planner_interface/initialization/LeggedRobotInitializer.h"

#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/constraint/LinearStateInputConstraint.h>
#include <ocs2_core/misc/LoadStdVectorOfPair.h>
#include <ocs2_core/soft_constraint/StateInputSoftConstraint.h>
#include <ocs2_core/soft_constraint/StateSoftConstraint.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematicsCppAd.h>

#include <ocs2_legged_robot/dynamics/LeggedRobotDynamicsAD.h>

// Boost
#include <boost/filesystem/operations.hpp>
#include <boost/filesystem/path.hpp>

#include <cmath>
#include <limits>
#include <set>
#include <sstream>

namespace wolf_planner {
namespace {

void validateJointPositions(const pinocchio::Model& model, const vector_t& positions, const char* setting,
                            bool allowContinuous = false) {
  if (positions.size() != model.nq - 6 || !positions.allFinite()) {
    throw std::invalid_argument(std::string(setting) + " must contain one finite position per actuated joint");
  }
  for (pinocchio::JointIndex index = 1; index < model.njoints; ++index) {
    const auto coordinate = model.joints[index].idx_q();
    if (coordinate < 6) continue;
    const scalar_t lower = model.lowerPositionLimit[coordinate];
    const scalar_t upper = model.upperPositionLimit[coordinate];
    const scalar_t position = positions[coordinate - 6];
    const bool continuousArmJoint = model.names[index] == spotKinovaArmJoints.front() ||
                                    model.names[index] == spotKinovaArmJoints.back();
    if (allowContinuous && continuousArmJoint && lower == -std::numeric_limits<scalar_t>::infinity() &&
        upper == std::numeric_limits<scalar_t>::infinity()) continue;
    if (!std::isfinite(lower) || !std::isfinite(upper) || lower > upper) {
      throw std::invalid_argument("Invalid URDF position limits for " + model.names[index]);
    }
    if (position < lower || position > upper) {
      std::ostringstream error;
      error << setting << ": " << model.names[index] << "=" << position
            << " is outside URDF position limits [" << lower << ", " << upper << "]";
      throw std::invalid_argument(error.str());
    }
  }
}

std::unique_ptr<StateInputCost> spotKinovaArmLimitCost(const pinocchio::Model& model,
                                                          const CentroidalModelInfo& info) {
  matrix_t C = matrix_t::Zero(12, info.stateDim);
  matrix_t D = matrix_t::Zero(12, info.inputDim);
  vector_t e(12);
  Eigen::Index row = 0;
  for (std::size_t arm = 0; arm < spotKinovaArmJoints.size(); ++arm) {
    const auto& joint = model.joints[model.getJointId(spotKinovaArmJoints[arm])];
    const auto q = joint.idx_q();
    const auto stateIndex = 6 + q;
    const auto inputIndex = 3 * info.numThreeDofContacts + joint.idx_v() - 6;
    if (arm == 1 || arm == 2) {
      C(row, stateIndex) = 1.0;
      e[row++] = -model.lowerPositionLimit[q];
      C(row, stateIndex) = -1.0;
      e[row++] = model.upperPositionLimit[q];
    }
    // Keep an interior velocity reserve before the physical policy check.
    const double velocity = 0.75 * model.velocityLimit[joint.idx_v()];
    D(row, inputIndex) = 1.0;
    e[row++] = velocity;
    D(row, inputIndex) = -1.0;
    e[row++] = velocity;
  }
  // The embedded SQP includes soft state-input costs in the subproblem.
  // Reserve margin inside the URDF speed limits and independently reject
  // any horizon that violates the original actuator limits.
  auto bounds = std::make_unique<LinearStateInputConstraint>(e.head(row), C.topRows(row), D.topRows(row));
  auto penalty = std::make_unique<RelaxedBarrierPenalty>(RelaxedBarrierPenalty::Config{0.05, 0.025});
  return std::make_unique<StateInputSoftConstraint>(std::move(bounds), std::move(penalty));
}

void useConservativeCollisionBoxes(pinocchio::GeometryModel& model) {
  for (auto& object : model.geometryObjects) {
    if (object.geometry->getObjectType() != hpp::fcl::OT_BVH) continue;
    object.geometry->computeLocalAABB();
    const auto& bounds = object.geometry->aabb_local;
    const Eigen::Vector3d center = (bounds.min_ + bounds.max_) * 0.5;
    const Eigen::Vector3d dimensions = bounds.max_ - bounds.min_;
    if (!center.allFinite() || !dimensions.allFinite() || (dimensions.array() < 0.0).any()) {
      throw std::invalid_argument("Invalid collision mesh bounds for " + object.name);
    }
    // Each box contains the mesh. Keep its placement relative to the same
    // body so the MPC uses the conservative envelope throughout the horizon.
    object.placement.translation() += object.placement.rotation() * center;
    object.geometry.reset(new hpp::fcl::Box(dimensions.cwiseMax(1e-6)));
  }
}

}  // namespace

LeggedInterface::LeggedInterface(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile,
                                 bool useHardFrictionConeConstraint)
    : useHardFrictionConeConstraint_(useHardFrictionConeConstraint) {
  // check that task file exists
  boost::filesystem::path taskFilePath(taskFile);
  if (boost::filesystem::exists(taskFilePath)) {
    std::cerr << "[LeggedInterface] Loading task file: " << taskFilePath << std::endl;
  } else {
    throw std::invalid_argument("[LeggedInterface] Task file not found: " + taskFilePath.string());
  }

  // check that urdf file exists
  boost::filesystem::path urdfFilePath(urdfFile);
  if (boost::filesystem::exists(urdfFilePath)) {
    std::cerr << "[LeggedInterface] Loading Pinocchio model from: " << urdfFilePath << std::endl;
  } else {
    throw std::invalid_argument("[LeggedInterface] URDF file not found: " + urdfFilePath.string());
  }

  // check that targetCommand file exists
  boost::filesystem::path referenceFilePath(referenceFile);
  if (boost::filesystem::exists(referenceFilePath)) {
    std::cerr << "[LeggedInterface] Loading target command settings from: " << referenceFilePath << std::endl;
  } else {
    throw std::invalid_argument("[LeggedInterface] targetCommand file not found: " + referenceFilePath.string());
  }

  bool verbose = false;
  loadData::loadCppDataType(taskFile, "wolf_planner_interface.verbose", verbose);

  // load setting from loading file
  boost::property_tree::ptree taskSettings;
  boost::property_tree::read_info(taskFile, taskSettings);
  const auto profile = taskSettings.get_optional<std::string>("model_settings.profile");
  if (profile && *profile != spotKinovaProfile) {
    throw std::invalid_argument("Unsupported Wolf centroidal model profile: " + *profile);
  }
  spotKinovaModel_ = profile.has_value();
  modelSettings_ = loadModelSettings(taskFile, "model_settings", verbose);
  loadData::loadCppDataType(taskFile, "model_settings.modelFolderCppAd", modelSettings_.modelFolderCppAd);
  loadData::loadStdVector(taskFile, "model_settings.jointNames", modelSettings_.jointNames);
  loadData::loadStdVector(taskFile, "model_settings.contactNames3DoF", modelSettings_.contactNames3DoF);
  modelSettings_.modelFolderCppAd = modelCacheDirectory(
      modelSettings_.modelFolderCppAd, {taskFile, urdfFile, referenceFile}).string();

  mpcSettings_ = mpc::loadSettings(taskFile, "mpc", verbose);
  sqpSettings_ = sqp::loadSettings(taskFile, "sqp", verbose);
  rolloutSettings_ = rollout::loadSettings(taskFile, "rollout", verbose);
}

void LeggedInterface::setModelCacheNamespace(const std::string& instance, const std::string& cacheRoot) {
  if (problemPtr_ || cacheNamespaceConfigured_) {
    throw std::logic_error("Model cache namespace must be selected once before model construction");
  }
  const auto root = cacheRoot.empty() ? defaultModelCacheRoot() : std::filesystem::path(cacheRoot);
  if (!root.is_absolute()) throw std::invalid_argument("codegen_cache_directory must be an absolute path");
  const auto contentKey = std::filesystem::path(modelSettings_.modelFolderCppAd).filename();
  modelSettings_.modelFolderCppAd = (root / contentKey / modelCacheInstance(instance)).string();
  cacheNamespaceConfigured_ = true;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void LeggedInterface::setupOptimalControlProblem(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile,
                                                 bool verbose) {

  setupModel(taskFile, urdfFile, referenceFile, verbose);

  setupReferenceManager(taskFile, urdfFile, referenceFile, verbose);

  // Optimal control problem
  problemPtr_ = std::make_unique<OptimalControlProblem>();

  // Dynamics
  problemPtr_->dynamicsPtr = std::make_unique<LeggedRobotDynamicsAD>(
      *pinocchioInterfacePtr_, centroidalModelInfo_, "dynamics", modelSettings_);

  // Cost terms
  problemPtr_->costPtr->add("baseTrackingCost", getBaseTrackingCost(taskFile, centroidalModelInfo_, verbose));
  if (spotKinovaModel_) {
    problemPtr_->softConstraintPtr->add("armJointBounds",
        spotKinovaArmLimitCost(pinocchioInterfacePtr_->getModel(), centroidalModelInfo_));
    double toolWeight;
    loadData::loadCppDataType(taskFile, "spot_kinova.toolPositionWeight", toolWeight);
    toolKinematics_ = getEeKinematicsPtr({spotKinovaTool}, "kinova_tool");
    toolReference_ = std::make_shared<ToolPositionReference>();
    auto tracking = std::make_unique<ToolPositionCost>(*toolKinematics_, toolWeight, toolReference_);
    problemPtr_->finalCostPtr->add("toolPositionTracking", std::unique_ptr<StateCost>(tracking->clone()));
    problemPtr_->stateCostPtr->add("toolPositionTracking", std::move(tracking));
  }

  // Constraint terms
  // friction cone settings
  scalar_t frictionCoefficient = 0.7;
  RelaxedBarrierPenalty::Config barrierPenaltyConfig;
  std::tie(frictionCoefficient, barrierPenaltyConfig) = loadFrictionConeSettings(taskFile, verbose);

  for (size_t i = 0; i < centroidalModelInfo_.numThreeDofContacts; i++) {
    const std::string& footName = modelSettings_.contactNames3DoF[i];
    std::unique_ptr<EndEffectorKinematics<scalar_t>> eeKinematicsPtr = getEeKinematicsPtr({footName}, footName);

    if (useHardFrictionConeConstraint_) {
      problemPtr_->inequalityConstraintPtr->add(footName + "_frictionCone", getFrictionConeConstraint(i, frictionCoefficient));
    } else {
      problemPtr_->softConstraintPtr->add(footName + "_frictionCone", getFrictionConeSoftConstraint(i, frictionCoefficient, barrierPenaltyConfig));
    }
    problemPtr_->equalityConstraintPtr->add(footName + "_zeroForce", std::unique_ptr<StateInputConstraint>(new ZeroForceConstraint(
                                                                         *referenceManagerPtr_, i, centroidalModelInfo_)));
    problemPtr_->equalityConstraintPtr->add(footName + "_zeroVelocity", getZeroVelocityConstraint(*eeKinematicsPtr, i));
    problemPtr_->equalityConstraintPtr->add(footName + "_normalVelocity", std::unique_ptr<StateInputConstraint>(new NormalVelocityConstraintCppAd(*referenceManagerPtr_, *eeKinematicsPtr, i)));
  }

  // Self-collision avoidance constraint
  problemPtr_->stateSoftConstraintPtr->add("selfCollision", getSelfCollisionConstraint(*pinocchioInterfacePtr_, urdfFile, taskFile, "selfCollision", verbose));
  if (spotKinovaModel_) {
    problemPtr_->stateSoftConstraintPtr->add("armSelfCollision",
        getSelfCollisionConstraint(*pinocchioInterfacePtr_, urdfFile, taskFile, "armSelfCollision", verbose));
  }

  setupPreComputation(taskFile, urdfFile, referenceFile, verbose);

  // Rollout
  rolloutPtr_ = std::make_unique<TimeTriggeredRollout>(*problemPtr_->dynamicsPtr, rolloutSettings_);

  // Initialization
  constexpr bool extendNormalizedNomentum = true;
  initializerPtr_ = std::make_unique<LeggedRobotInitializer>(centroidalModelInfo_, *referenceManagerPtr_, extendNormalizedNomentum);
}

bool LeggedInterface::setToolTarget(const vector_t& measuredState, const Eigen::Vector3d& position, bool baseRelative) {
  if (!toolReference_ || !position.allFinite() || measuredState.size() != centroidalModelInfo_.stateDim ||
      !measuredState.allFinite()) return false;
  Eigen::Vector3d worldPosition = position;
  if (baseRelative) {
    const Eigen::Vector3d zyx = measuredState.segment<3>(9);
    worldPosition = measuredState.segment<3>(6) + getRotationMatrixFromZyxEulerAngles(zyx) * position;
  }
  const double travel = (worldPosition - toolKinematics_->getPosition(measuredState).front()).norm();
  if (!std::isfinite(travel) || travel > 0.10) return false;
  toolReference_->setTarget({position, baseRelative});
  return true;
}

bool LeggedInterface::holdMeasuredToolPosition(const vector_t& measuredState) {
  if (!toolReference_ || measuredState.size() != centroidalModelInfo_.stateDim || !measuredState.allFinite()) {
    return false;
  }
  vector_t baseRelativeState = measuredState;
  baseRelativeState.segment<6>(6).setZero();
  const Eigen::Vector3d position = toolKinematics_->getPosition(baseRelativeState).front();
  if (!position.allFinite()) return false;
  toolReference_->setTarget({position, true});
  return true;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void LeggedInterface::setupModel(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile,
                                 bool /*verbose*/) {
  // Validate names before the model factory resolves frames. Unknown or repeated
  // contacts would otherwise become ambiguous geometry indices downstream.
  const auto& joints = modelSettings_.jointNames;
  const auto& contacts = modelSettings_.contactNames3DoF;
  const auto actuatorCount = spotKinovaModel_ ? 16u : 12u;
  if (joints.size() != actuatorCount || std::set<std::string>(joints.begin(), joints.end()).size() != actuatorCount) {
    throw std::invalid_argument(spotKinovaModel_ ? "model_settings.jointNames must contain sixteen unique scalar joints"
                                               : "model_settings.jointNames must contain twelve unique scalar leg joints");
  }
  if (contacts.size() != 4 || std::set<std::string>(contacts.begin(), contacts.end()).size() != 4) {
    throw std::invalid_argument("model_settings.contactNames3DoF must contain four unique contact frames");
  }
  // PinocchioInterface
  pinocchioInterfacePtr_ = std::make_unique<PinocchioInterface>(
      spotKinovaModel_ ? createSpotKinovaModel(urdfFile, joints)
                       : centroidal_model::createPinocchioInterface(urdfFile, joints));

  // The configured state weights and initial joint values use jointNames.
  // Pinocchio reduces a model without promising to reorder its coordinates.
  // Refuse a mismatch instead of applying another leg's state/cost weights.
  const auto& model = pinocchioInterfacePtr_->getModel();
  std::vector<std::string> coordinates(model.nq - 6);
  for (pinocchio::JointIndex index = 1; index < model.njoints; ++index) {
    const auto& joint = model.joints[index];
    if (joint.idx_q() < 6) continue;
    if (joint.nq() != 1 || joint.nv() != 1) {
      throw std::invalid_argument("Wolf MPC requires scalar actuated joints");
    }
    coordinates.at(joint.idx_q() - 6) = model.names[index];
  }
  if (coordinates != modelSettings_.jointNames) {
    throw std::invalid_argument("task.info model_settings.jointNames must follow the reduced Pinocchio coordinate order");
  }
  for (const auto& contact : contacts) {
    if (!model.existBodyName(contact)) {
      throw std::invalid_argument("Unknown contact body in model_settings.contactNames3DoF: " + contact);
    }
  }

  // Keep the configured posture on the same bounded coordinate branch as the
  // controller. Equivalent angles separated by 2*pi have identical kinematics
  // but a different quadratic tracking error and postural command.
  const auto defaultJoints = centroidal_model::loadDefaultJointState(model.nq - 6, referenceFile);
  validateJointPositions(model, defaultJoints, "reference.info defaultJointState", spotKinovaModel_);

  // CentroidalModelInfo
  const auto modelType = centroidal_model::loadCentroidalType(taskFile);
  if (spotKinovaModel_ && modelType != CentroidalModelType::FullCentroidalDynamics) {
    throw std::invalid_argument("spot_kinova_v1 requires full centroidal dynamics");
  }
  centroidalModelInfo_ = centroidal_model::createCentroidalModelInfo(
      *pinocchioInterfacePtr_, modelType,
      defaultJoints, modelSettings_.contactNames3DoF, modelSettings_.contactNames6DoF);

  if (centroidalModelInfo_.actuatedDofNum != actuatorCount ||
      centroidalModelInfo_.numThreeDofContacts != 4 ||
      centroidalModelInfo_.numSixDofContacts != 0) {
    throw std::invalid_argument("Wolf MPC requires the profile's actuator count and four 3-DoF foot contacts");
  }

  initialState_.setZero(centroidalModelInfo_.stateDim);
  loadData::loadEigenMatrix(taskFile, "initialState", initialState_);
  if (!initialState_.allFinite()) {
    throw std::invalid_argument("task.info initialState must be finite");
  }
  validateJointPositions(model, initialState_.tail(centroidalModelInfo_.actuatedDofNum), "task.info initialState",
                         spotKinovaModel_);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void LeggedInterface::setupReferenceManager(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile,
                                            bool verbose) {
  auto swingTrajectoryPlanner = std::make_unique<SwingTrajectoryPlanner>(loadSwingTrajectorySettings(taskFile, "swing_trajectory_config", verbose), 4);
  referenceManagerPtr_ = std::make_shared<LeggedReferenceManager>(centroidalModelInfo_,
                                                                         loadGaitSchedule(referenceFile, verbose),
                                                                         std::move(swingTrajectoryPlanner));
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void LeggedInterface::setupPreComputation(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile,
                                          bool verbose) {
  problemPtr_->preComputationPtr = std::make_unique<LeggedRobotPreComputation>(
      *pinocchioInterfacePtr_, centroidalModelInfo_, *referenceManagerPtr_->getSwingTrajectoryPlanner(), modelSettings_);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
std::shared_ptr<GaitSchedule> LeggedInterface::loadGaitSchedule(const std::string& file, bool verbose) const {
  const auto initModeSchedule = loadModeSchedule(file, "initialModeSchedule", false);
  const auto defaultModeSequenceTemplate = loadModeSequenceTemplate(file, "defaultModeSequenceTemplate", false);

  // display
  if (verbose) {
    std::cerr << "\n#### Modes Schedule: ";
    std::cerr << "\n#### =============================================================================\n";
    std::cerr << "Initial Modes Schedule: \n" << initModeSchedule;
    std::cerr << "Default Modes Sequence Template: \n" << defaultModeSequenceTemplate;
    std::cerr << "#### =============================================================================\n";
  }

  return std::make_shared<GaitSchedule>(initModeSchedule, defaultModeSequenceTemplate, modelSettings_.phaseTransitionStanceTime);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
matrix_t LeggedInterface::initializeInputCostWeight(const std::string& taskFile, const CentroidalModelInfo& info) {
  const size_t totalContactDim = 3 * info.numThreeDofContacts;

  const auto& model = pinocchioInterfacePtr_->getModel();
  auto& data = pinocchioInterfacePtr_->getData();
  const auto q = centroidal_model::getGeneralizedCoordinates(initialState_, centroidalModelInfo_);
  pinocchio::computeJointJacobians(model, data, q);
  pinocchio::updateFramePlacements(model, data);

  matrix_t base2feetJac(totalContactDim, info.actuatedDofNum);
  for (size_t i = 0; i < info.numThreeDofContacts; i++) {
    matrix_t jac = matrix_t::Zero(6, info.generalizedCoordinatesNum);
    pinocchio::getFrameJacobian(model, data, model.getBodyId(modelSettings_.contactNames3DoF[i]), pinocchio::LOCAL_WORLD_ALIGNED, jac);
    base2feetJac.block(3 * i, 0, 3, info.actuatedDofNum) = jac.block(0, 6, 3, info.actuatedDofNum);
  }

  matrix_t rTaskspace(info.inputDim, info.inputDim);
  loadData::loadEigenMatrix(taskFile, "R", rTaskspace);
  if (spotKinovaModel_) {
    matrix_t transform = matrix_t::Zero(info.inputDim, info.inputDim);
    transform.topLeftCorner(totalContactDim, totalContactDim).setIdentity();
    transform.block(totalContactDim, totalContactDim, totalContactDim, info.actuatedDofNum) = base2feetJac;
    for (std::size_t arm = 0; arm < spotKinovaArmJoints.size(); ++arm) {
      const auto& joint = model.joints[model.getJointId(spotKinovaArmJoints[arm])];
      const auto row = 2 * totalContactDim + arm;
      if (!std::isfinite(rTaskspace(row, row)) || rTaskspace(row, row) <= 0.0) {
        throw std::invalid_argument("Spot+Kinova arm velocity weights in R must be positive");
      }
      transform(row, totalContactDim + joint.idx_v() - 6) = 1.0;
    }
    return transform.transpose() * rTaskspace * transform;
  }
  matrix_t r = rTaskspace;
  // Joint velocities
  r.block(totalContactDim, totalContactDim, info.actuatedDofNum, info.actuatedDofNum) =
      base2feetJac.transpose() * rTaskspace.block(totalContactDim, totalContactDim, info.actuatedDofNum, info.actuatedDofNum) *
      base2feetJac;
  return r;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
std::unique_ptr<StateInputCost> LeggedInterface::getBaseTrackingCost(const std::string& taskFile, const CentroidalModelInfo& info,
                                                                     bool verbose) {
  matrix_t Q(info.stateDim, info.stateDim);
  loadData::loadEigenMatrix(taskFile, "Q", Q);
  matrix_t R = initializeInputCostWeight(taskFile, info);

  if (verbose) {
    std::cerr << "\n #### Base Tracking Cost Coefficients: ";
    std::cerr << "\n #### =============================================================================\n";
    std::cerr << "Q:\n" << Q << "\n";
    std::cerr << "R:\n" << R << "\n";
    std::cerr << " #### =============================================================================\n";
  }

  return std::make_unique<LeggedRobotStateInputQuadraticCost>(std::move(Q), std::move(R), info, *referenceManagerPtr_);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
std::pair<scalar_t, RelaxedBarrierPenalty::Config> LeggedInterface::loadFrictionConeSettings(const std::string& taskFile, bool verbose) {
  boost::property_tree::ptree pt;
  boost::property_tree::read_info(taskFile, pt);
  const std::string prefix = "frictionConeSoftConstraint.";

  scalar_t frictionCoefficient = 1.0;
  RelaxedBarrierPenalty::Config barrierPenaltyConfig;
  if (verbose) {
    std::cerr << "\n #### Friction Cone Settings: ";
    std::cerr << "\n #### =============================================================================\n";
  }
  loadData::loadPtreeValue(pt, frictionCoefficient, prefix + "frictionCoefficient", verbose);
  loadData::loadPtreeValue(pt, barrierPenaltyConfig.mu, prefix + "mu", verbose);
  loadData::loadPtreeValue(pt, barrierPenaltyConfig.delta, prefix + "delta", verbose);
  if (verbose) {
    std::cerr << " #### =============================================================================\n";
  }

  return {frictionCoefficient, barrierPenaltyConfig};
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
std::unique_ptr<StateInputConstraint> LeggedInterface::getFrictionConeConstraint(size_t contactPointIndex, scalar_t frictionCoefficient) {
  FrictionConeConstraint::Config frictionConeConConfig(frictionCoefficient);
  return std::make_unique<FrictionConeConstraint>(*referenceManagerPtr_, frictionConeConConfig, contactPointIndex, centroidalModelInfo_);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
std::unique_ptr<StateInputCost> LeggedInterface::getFrictionConeSoftConstraint(size_t contactPointIndex, scalar_t frictionCoefficient,
                                                                               const RelaxedBarrierPenalty::Config& barrierPenaltyConfig) {
  return std::make_unique<StateInputSoftConstraint>(getFrictionConeConstraint(contactPointIndex, frictionCoefficient),
                                                    std::make_unique<RelaxedBarrierPenalty>(barrierPenaltyConfig));
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
std::unique_ptr<EndEffectorKinematics<scalar_t>> LeggedInterface::getEeKinematicsPtr(const std::vector<std::string>& footNames,
                                                                                     const std::string& modelName) {
  std::unique_ptr<EndEffectorKinematics<scalar_t>> eeKinematicsPtr;

  const auto infoCppAd = centroidalModelInfo_.toCppAd();
  const CentroidalModelPinocchioMappingCppAd pinocchioMappingCppAd(infoCppAd);
  auto velocityUpdateCallback = [infoCppAd](const ad_vector_t& state, PinocchioInterfaceCppAd& pinocchioInterfaceAd) {
    const ad_vector_t q = centroidal_model::getGeneralizedCoordinates(state, infoCppAd);
    updateCentroidalDynamics(pinocchioInterfaceAd, infoCppAd, q);
  };
  eeKinematicsPtr.reset(new PinocchioEndEffectorKinematicsCppAd(*pinocchioInterfacePtr_, pinocchioMappingCppAd, footNames,
                                                                centroidalModelInfo_.stateDim, centroidalModelInfo_.inputDim,
                                                                velocityUpdateCallback, modelName, modelSettings_.modelFolderCppAd,
                                                                modelSettings_.recompileLibrariesCppAd, modelSettings_.verboseCppAd));

  return eeKinematicsPtr;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
std::unique_ptr<StateInputConstraint> LeggedInterface::getZeroVelocityConstraint(const EndEffectorKinematics<scalar_t>& eeKinematics,
                                                                                 size_t contactPointIndex) {
  auto eeZeroVelConConfig = [](scalar_t positionErrorGain) {
    EndEffectorLinearConstraint::Config config;
    config.b.setZero(3);
    config.Av.setIdentity(3, 3);
    if (!numerics::almost_eq(positionErrorGain, 0.0)) {
      config.Ax.setZero(3, 3);
      config.Ax(2, 2) = positionErrorGain;
    }
    return config;
  };
  return std::unique_ptr<StateInputConstraint>(new ZeroVelocityConstraintCppAd(*referenceManagerPtr_, eeKinematics, contactPointIndex,
                                                                               eeZeroVelConConfig(modelSettings_.positionErrorGain)));
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
std::unique_ptr<StateCost> LeggedInterface::getSelfCollisionConstraint(const PinocchioInterface& pinocchioInterface,
                                                                       const std::string& urdfFile, const std::string& taskFile,
                                                                       const std::string& prefix,
                                                                       bool verbose) {
  std::vector<std::pair<size_t, size_t>> collisionObjectPairs;
  std::vector<std::pair<std::string, std::string>> collisionLinkPairs;
  scalar_t mu = 1e-2;
  scalar_t delta = 1e-3;
  scalar_t minimumDistance = 0.0;

  boost::property_tree::ptree pt;
  boost::property_tree::read_info(taskFile, pt);
  if (verbose) {
    std::cerr << "\n #### SelfCollision Settings: ";
    std::cerr << "\n #### =============================================================================\n";
  }
  loadData::loadPtreeValue(pt, mu, prefix + ".mu", verbose);
  loadData::loadPtreeValue(pt, delta, prefix + ".delta", verbose);
  loadData::loadPtreeValue(pt, minimumDistance, prefix + ".minimumDistance", verbose);
  loadData::loadStdVectorOfPair(taskFile, prefix + ".collisionObjectPairs", collisionObjectPairs, verbose);
  loadData::loadStdVectorOfPair(taskFile, prefix + ".collisionLinkPairs", collisionLinkPairs, verbose);

  auto geometry = std::make_unique<PinocchioGeometryInterface>(pinocchioInterface, urdfFile, collisionLinkPairs, collisionObjectPairs);
  if (spotKinovaModel_) useConservativeCollisionBoxes(geometry->getGeometryModel());
  if (verbose) {
    std::cerr << " #### =============================================================================\n";
    const size_t numCollisionPairs = geometry->getNumCollisionPairs();
    std::cerr << "SelfCollision: Testing for " << numCollisionPairs << " collision pairs\n";
  }

  std::unique_ptr<StateConstraint> constraint = std::make_unique<LeggedSelfCollisionConstraint>(
      CentroidalModelPinocchioMapping(centroidalModelInfo_), *geometry, minimumDistance);
  if (prefix == "selfCollision") geometryInterfacePtr_ = std::move(geometry);

  auto penalty = std::make_unique<RelaxedBarrierPenalty>(RelaxedBarrierPenalty::Config{mu, delta});

  return std::make_unique<StateSoftConstraint>(std::move(constraint), std::move(penalty));
}

}  // namespace wolf_planner

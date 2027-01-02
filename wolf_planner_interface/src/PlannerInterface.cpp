/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <ocs2_core/misc/LinearInterpolation.h>
#include <ocs2_core/thread_support/SetThreadPriority.h>
#include "wolf_planner_interface/PlannerInterface.h"
#include "wolf_planner_interface/ContactMode.h"
#include "wolf_planner_interface/SpotKinovaModel.h"
#include "wolf_planner_interface/cost/ToolPositionCost.h"
#include "wolf_planner_interface/ros2/CommandInterface.h"
#include "wolf_planner_interface/ros2/Parameters.h"
#include "wolf_planner_interface/visualization/PlannerVisualization.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <set>
#include <stdexcept>

namespace wolf_planner {
namespace {
constexpr std::size_t mpcTimingSampleLimit = 8192;
using Milliseconds = std::chrono::duration<double, std::milli>;
}
PlannerInterface::~PlannerInterface() { shutdownWorker(); }

bool PlannerInterface::setup(const rclcpp::Node::SharedPtr& node, const std::string& taskFile,
    const std::string& urdfFile, const std::string& referenceFile, bool verbose) {
  nodeHandle_ = node;
  worldFrame_ = parameter(node, "planning_frame", std::string("world"));
  if (worldFrame_.empty() || worldFrame_.front() == '/') throw std::invalid_argument("planning_frame must be a nonempty TF frame without a leading slash");
  setupLeggedInterface(taskFile, urdfFile, referenceFile, verbose);
  const auto& info = leggedInterface_->getCentroidalModelInfo();
  if (info.numThreeDofContacts != 4 || info.numSixDofContacts != 0 ||
      info.stateDim != 12 + info.actuatedDofNum || info.inputDim != 12 + info.actuatedDofNum) {
    throw std::invalid_argument("The Wolf controller transport requires four point contacts and a 6-DoF floating base");
  }
  const auto& footNames = leggedInterface_->modelSettings().contactNames3DoF;
  if (footNames.size() != 4 || std::set<std::string>(footNames.begin(), footNames.end()).size() != 4) {
    throw std::invalid_argument("contactNames3DoF must contain four unique names in LF,LH,RF,RH order");
  }
  const auto order = parameter(node, "contact_order", std::vector<std::string>{"LF", "LH", "RF", "RH"});
  if (order != std::vector<std::string>{"LF", "LH", "RF", "RH"}) {
    throw std::invalid_argument("contact_order must be [LF,LH,RF,RH], matching task.info contactNames3DoF");
  }
  setupPinocchioKinematics();
  mpcDesFootPositions_.assign(4, vector3_t::Zero());
  mpcDesFootVelocities_.assign(4, vector3_t::Zero());
  mpcDesContactForces_.assign(4, vector3_t::Zero());
  mpcDesJointPositions_.setZero(info.actuatedDofNum);
  mpcDesJointVelocities_.setZero(info.actuatedDofNum);
  safetyChecker_ = std::make_shared<SafetyChecker>(info);
  commands_ = std::make_shared<CommandInterface>(node, leggedInterface_->getReferenceManagerPtr(),
      leggedInterface_->getLeggedReferenceManagerPtr()->getGaitSchedule(), referenceFile,
      parameter(node, "gait_file", std::string{}), topicPrefix_, worldFrame_, info.actuatedDofNum,
      leggedInterface_->mpcSettings().timeHorizon_,
      leggedInterface_->usesSpotKinovaModel() ? spotKinovaArmJoints.size() : 0);
  mpc_->getSolverPtr()->setReferenceManager(leggedInterface_->getReferenceManagerPtr());
  mpc_->getSolverPtr()->addSynchronizedModule(commands_);
  if (auto tool = leggedInterface_->getToolReference()) {
    mpc_->getSolverPtr()->addSynchronizedModule(tool);
  }
  setupSynchronizedModules();
  if (parameter(node, "visualize", true)) {
    visualization_ = std::make_shared<PlannerVisualization>(node, leggedInterface_, topicPrefix_, worldFrame_);
  }
  return true;
}

void PlannerInterface::setupPinocchioKinematics() {
  const auto& info = leggedInterface_->getCentroidalModelInfo();
  pinocchioMapping_ = std::make_shared<CentroidalModelPinocchioMapping>(info);
  pinocchioMapping_->setPinocchioInterface(leggedInterface_->getPinocchioInterface());
  eeKinematics_ = std::make_shared<PinocchioEndEffectorKinematics>(leggedInterface_->getPinocchioInterface(),
      *pinocchioMapping_, leggedInterface_->modelSettings().contactNames3DoF);
  eeKinematics_->setPinocchioInterface(leggedInterface_->getPinocchioInterface());
  const auto& model = leggedInterface_->getPinocchioInterface().getModel();
  // The root uses translation + spherical-ZYX. Every actuated coordinate must have a name.
  jointNames_.assign(info.actuatedDofNum, std::string{});
  for (pinocchio::JointIndex index = 1; index < model.njoints; ++index) {
    const auto& joint = model.joints[index];
    if (joint.idx_q() < 6) continue;
    if (joint.nq() != 1 || joint.nv() != 1 || joint.idx_q() - 6 >= static_cast<int>(jointNames_.size())) {
      throw std::invalid_argument("Wolf postural transport requires scalar actuated joints");
    }
    jointNames_.at(joint.idx_q() - 6) = model.names[index];
  }
  for (const auto& name : jointNames_) if (name.empty()) throw std::invalid_argument("Incomplete MPC joint-name mapping");
}

void PlannerInterface::setupMrt() {
  if (mpcThread_.joinable()) throw std::logic_error("MPC worker already initialized");
  const double frequency = leggedInterface_->mpcSettings().mpcDesiredFrequency_;
  if (!std::isfinite(frequency) || frequency <= 0) throw std::invalid_argument("mpcDesiredFrequency must be positive");
  const auto* timing = std::getenv("WOLF_MPC_PROFILE_TIMING");
  profileMpcTiming_ = timing && std::string(timing) == "1";
  if (profileMpcTiming_) {
    mpcTimingSamples_.reserve(mpcTimingSampleLimit);
    if (const auto* path = std::getenv("WOLF_MPC_TIMING_TRACE")) mpcTimingTracePath_ = path;
  }
  mpcMrtInterface_ = std::make_shared<MPC_MRT_Interface>(*mpc_);
  mpcMrtInterface_->initRollout(&leggedInterface_->getRollout());
  threadRunning_ = true;
  mpcThread_ = std::thread(&PlannerInterface::runMpc, this);
  if (parameter(nodeHandle_, "set_thread_priority", false)) {
    setThreadPriority(leggedInterface_->sqpSettings().threadPriority, mpcThread_);
  }
}

void PlannerInterface::runMpc() {
  const auto period = std::chrono::duration_cast<TimingClock::duration>(
      std::chrono::duration<double>(1.0 / leggedInterface_->mpcSettings().mpcDesiredFrequency_));
  std::unique_lock<std::mutex> lock(workerMutex_);
  while (threadRunning_) {
    workerCondition_.wait(lock, [this] { return !threadRunning_ || plannerRunning_; });
    if (!threadRunning_) break;
    const auto started = std::chrono::steady_clock::now();
    const auto next = started + period;
    try {
      // Only this worker advances the MPC. Reset/stop take the same lock.
      mpcMrtInterface_->advanceMpc();
      if (profileMpcTiming_) {
        const auto finished = TimingClock::now();
        if (mpcUpdateCount_ != 0) {
          mpcMaximumStartIntervalMs_ = std::max(mpcMaximumStartIntervalMs_, Milliseconds(started - mpcPreviousStart_).count());
        }
        mpcPreviousStart_ = started;
        ++mpcUpdateCount_;
        mpcDeadlineMisses_ += finished > next;
        mpcMaximumUpdateMs_ = std::max(mpcMaximumUpdateMs_, Milliseconds(finished - started).count());
        if (mpcTimingSamples_.size() < mpcTimingSampleLimit) mpcTimingSamples_.push_back({started, finished});
      }
    } catch (const std::exception& error) {
      RCLCPP_ERROR(nodeHandle_->get_logger(), "MPC solve failed: %s", error.what());
      failed_ = true; plannerRunning_ = false; commands_->disable();
    } catch (...) {
      RCLCPP_ERROR(nodeHandle_->get_logger(), "MPC solve failed with an unknown exception");
      failed_ = true; plannerRunning_ = false; commands_->disable();
    }
    workerCondition_.wait_until(lock, next, [this] { return !threadRunning_ || !plannerRunning_; });
  }
}

void PlannerInterface::starting(const SystemObservation& observation) {
  std::lock_guard<std::mutex> lock(workerMutex_);
  if (!mpcMrtInterface_) throw std::logic_error("setupMrt must precede starting");
  timeOffset_ = observation.time;
  auto initial = observation;
  initial.time = 0.0;
  lastObservationTime_ = 0.0; activePolicy_ = false; evaluatedPolicy_ = false; failed_ = false;
  coupledPolicy_.reset();
  coupledPoliciesAccepted_ = coupledPoliciesRejected_ = 0;
  if (leggedInterface_->usesSpotKinovaModel() && !leggedInterface_->holdMeasuredToolPosition(initial.state)) {
    throw std::invalid_argument("Cannot hold the measured tool position at coupled MPC startup");
  }
  mpcMrtInterface_->reset();
  mpcMrtInterface_->resetMpcNode(TargetTrajectories({initial.time}, {initial.state}, {initial.input}));
  commands_->reset(initial);
  mpcMrtInterface_->setCurrentObservation(initial);
  plannerRunning_ = true;
  workerCondition_.notify_one();
}

void PlannerInterface::stopping() {
  plannerRunning_ = false;
  workerCondition_.notify_one();
  std::lock_guard<std::mutex> lock(workerMutex_);
  if (commands_) commands_->disable();
  if (leggedInterface_) {
    if (auto tool = leggedInterface_->getToolReference()) tool->clear();
  }
  if (coupledPoliciesAccepted_ || coupledPoliciesRejected_) {
    RCLCPP_INFO(nodeHandle_->get_logger(), "WOLF_MPC_POLICIES accepted=%zu rejected=%zu",
                coupledPoliciesAccepted_, coupledPoliciesRejected_);
    coupledPoliciesAccepted_ = coupledPoliciesRejected_ = 0;
  }
  reportMpcTiming();
}

void PlannerInterface::reportMpcTiming() {
  if (mpcTimingSamples_.empty()) return;
  const auto period = std::chrono::duration_cast<TimingClock::duration>(
      std::chrono::duration<double>(1.0 / leggedInterface_->mpcSettings().mpcDesiredFrequency_));
  std::vector<double> durations, startIntervals;
  durations.reserve(mpcTimingSamples_.size());
  startIntervals.reserve(mpcTimingSamples_.size() - 1);
  for (std::size_t i = 0; i < mpcTimingSamples_.size(); ++i) {
    const auto& sample = mpcTimingSamples_[i];
    durations.push_back(Milliseconds(sample.finished - sample.started).count());
    if (i > 0) {
      startIntervals.push_back(Milliseconds(sample.started - mpcTimingSamples_[i - 1].started).count());
    }
  }
  std::sort(durations.begin(), durations.end());
  std::sort(startIntervals.begin(), startIntervals.end());
  const auto percentile = [](const std::vector<double>& values, double fraction) {
    if (values.empty()) return 0.0;
    return values[static_cast<std::size_t>(std::ceil(fraction * values.size())) - 1];
  };
  RCLCPP_INFO(nodeHandle_->get_logger(),
      "WOLF_MPC_TIMING updates=%zu measured=%zu misses=%zu p50_ms=%.3f p95_ms=%.3f p99_ms=%.3f max_ms=%.3f "
      "budget_ms=%.3f start_intervals_measured=%zu start_p50_ms=%.3f start_p95_ms=%.3f start_p99_ms=%.3f start_max_ms=%.3f",
      mpcUpdateCount_, durations.size(), mpcDeadlineMisses_, percentile(durations, 0.50),
      percentile(durations, 0.95), percentile(durations, 0.99), mpcMaximumUpdateMs_, Milliseconds(period).count(),
      startIntervals.size(), percentile(startIntervals, 0.50), percentile(startIntervals, 0.95),
      percentile(startIntervals, 0.99), mpcMaximumStartIntervalMs_);

  if (!mpcTimingTracePath_.empty()) {
    ++mpcTimingSession_;
    std::ofstream trace(mpcTimingTracePath_, mpcTimingSession_ == 1 ? std::ios::trunc : std::ios::app);
    if (mpcTimingSession_ == 1) trace << "session,update,start_ns,finish_ns,deadline_ns\n";
    const auto nanoseconds = [](auto time) {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(time.time_since_epoch()).count();
    };
    for (std::size_t i = 0; i < mpcTimingSamples_.size(); ++i) {
      const auto& sample = mpcTimingSamples_[i];
      trace << mpcTimingSession_ << ',' << i + 1 << ',' << nanoseconds(sample.started) << ','
            << nanoseconds(sample.finished) << ',' << nanoseconds(sample.started + period) << '\n';
    }
    trace.close();
    if (!trace) {
      RCLCPP_ERROR(nodeHandle_->get_logger(), "Could not write MPC timing trace to %s", mpcTimingTracePath_.c_str());
    }
  }
  mpcTimingSamples_.clear();
  mpcUpdateCount_ = 0;
  mpcDeadlineMisses_ = 0;
  mpcMaximumUpdateMs_ = 0.0;
  mpcMaximumStartIntervalMs_ = 0.0;
}

void PlannerInterface::clearFailure() {
  std::lock_guard<std::mutex> lock(workerMutex_);
  if (plannerRunning_) throw std::logic_error("Cannot rearm a running planner");
  failed_ = false;
}

void PlannerInterface::shutdownWorker() {
  plannerRunning_ = false; threadRunning_ = false;
  workerCondition_.notify_one();
  if (mpcThread_.joinable()) mpcThread_.join();
}

PlannerInterface::PolicyStatus PlannerInterface::fail(const std::string& reason) {
  failed_ = true;
  stopping();
  RCLCPP_ERROR(nodeHandle_->get_logger(), "Planner stopped: %s", reason.c_str());
  return PolicyStatus::Failed;
}

PlannerInterface::PolicyStatus PlannerInterface::updatePolicy(SystemObservation& observation) {
  if (failed_) return PolicyStatus::Failed;
  if (!plannerRunning_) return PolicyStatus::Waiting;
  const auto& info = leggedInterface_->getCentroidalModelInfo();
  observation.time -= timeOffset_;
  if (!std::isfinite(observation.time) || observation.time < lastObservationTime_ ||
      observation.state.size() != info.stateDim || observation.input.size() != info.inputDim ||
      !observation.state.allFinite() || !observation.input.allFinite() || observation.mode > 15) {
    return fail("Invalid or backwards observation");
  }
  lastObservationTime_ = observation.time;
  mpcMrtInterface_->setCurrentObservation(observation);
  commands_->setObservation(observation);
  if (!mpcMrtInterface_->initialPolicyReceived()) return PolicyStatus::Waiting;
  const bool updated = mpcMrtInterface_->updatePolicy();
  activePolicy_ |= updated;
  if (!activePolicy_) return PolicyStatus::Waiting;
  try {
    const bool coupled = leggedInterface_->usesSpotKinovaModel();
    const auto& candidate = mpcMrtInterface_->getPolicy();
    if (coupled && updated) {
      try {
        validateSpotKinovaPolicy(leggedInterface_->getPinocchioInterface(), info,
                                leggedInterface_->modelSettings().contactNames3DoF, candidate);
        if (!candidate.controllerPtr_) throw std::invalid_argument("Missing coupled policy controller");
        coupledPolicy_ = candidate;
        coupledPolicyReceived_ = std::chrono::steady_clock::now();
        ++coupledPoliciesAccepted_;
      } catch (const InfeasibleSpotKinovaPolicy& error) {
        ++coupledPoliciesRejected_;
        RCLCPP_WARN_THROTTLE(nodeHandle_->get_logger(), *nodeHandle_->get_clock(), 1000,
                             "Discarded infeasible coupled MPC horizon: %s", error.what());
      }
    }
    if (coupled && !coupledPolicy_) return PolicyStatus::Waiting;
    constexpr std::chrono::milliseconds maxCoupledPolicyAge(100);
    if (coupled && (std::chrono::steady_clock::now() - coupledPolicyReceived_ > maxCoupledPolicyAge ||
                    observation.time - coupledPolicy_->timeTrajectory_.front() >
                        std::chrono::duration<double>(maxCoupledPolicyAge).count())) {
      return fail("No feasible coupled MPC policy available within 100 ms");
    }
    const auto& policy = coupled ? *coupledPolicy_ : candidate;
    if (policy.timeTrajectory_.empty() || observation.time < policy.timeTrajectory_.front() ||
        observation.time > policy.timeTrajectory_.back()) {
      // A slow first solve can already be obsolete. Wait for a fresh solution within
      // the node's bounded startup interval; never extrapolate an expired policy.
      if (!evaluatedPolicy_) return PolicyStatus::Waiting;
      return fail("MPC policy is outside its valid time horizon");
    }
    vector_t optimizedState, optimizedInput;
    if (coupled) {
      optimizedState = LinearInterpolation::interpolate(observation.time, policy.timeTrajectory_, policy.stateTrajectory_);
      optimizedInput = policy.controllerPtr_->computeInput(observation.time, observation.state);
      plannedMode_ = policy.modeSchedule_.modeAtTime(observation.time);
    } else {
      mpcMrtInterface_->evaluatePolicy(observation.time, observation.state, optimizedState, optimizedInput, plannedMode_);
    }
    if (optimizedState.size() != info.stateDim || optimizedInput.size() != info.inputDim ||
        !optimizedState.allFinite() || !optimizedInput.allFinite() || plannedMode_ > 15 ||
        !safetyChecker_->check(observation, optimizedState, optimizedInput)) {
      return fail("Invalid MPC output or failed orientation check");
    }
    observation.input = optimizedInput;
    auto& pinocchioInterface = leggedInterface_->getPinocchioInterface();
    const auto& model = pinocchioInterface.getModel();
    auto& data = pinocchioInterface.getData();
    const vector_t configuration = pinocchioMapping_->getPinocchioJointPosition(optimizedState);
    updateCentroidalDynamics(pinocchioInterface, info, configuration);
    const vector_t velocity = pinocchioMapping_->getPinocchioJointVelocity(optimizedState, optimizedInput);
    pinocchio::forwardKinematics(model, data, configuration, velocity);
    pinocchio::updateFramePlacements(model, data);
    mpcDesBasePosition_ = configuration.head<3>();
    mpcDesBaseLinearVelocity_ = velocity.head<3>();
    const vector3_t angles = configuration.segment<3>(3);
    const vector3_t angleRates = velocity.segment<3>(3);
    mpcDesBaseQuat_ = Eigen::Quaterniond(getRotationMatrixFromZyxEulerAngles(angles)).normalized();
    mpcDesBaseAngularVelocity_ = getGlobalAngularVelocityFromEulerAnglesZyxDerivatives(angles, angleRates);
    mpcDesJointPositions_ = configuration.tail(info.actuatedDofNum);
    mpcDesJointVelocities_ = velocity.tail(info.actuatedDofNum);
    if (coupled && std::all_of(policy.modeSchedule_.modeSequence.begin(), policy.modeSchedule_.modeSequence.end(),
                              [](auto mode) { return mode == ModeNumber::STANCE; })) {
      // In steady stance, the arm lookahead supplies a position error even
      // when the policy starts from the latest measured joint state. During
      // a gait, evaluate arms, base and feet at the same policy time.
      constexpr double armLookahead = 0.10;
      constexpr auto armJoints = spotKinovaArmJoints.size();
      const double referenceTime = std::min(observation.time + armLookahead, policy.timeTrajectory_.back());
      const auto armState = LinearInterpolation::interpolate(referenceTime, policy.timeTrajectory_, policy.stateTrajectory_);
      const auto armInput = LinearInterpolation::interpolate(referenceTime, policy.timeTrajectory_, policy.inputTrajectory_);
      mpcDesJointPositions_.head<armJoints>() = armState.segment<armJoints>(12);
      mpcDesJointVelocities_.head<armJoints>() = armInput.segment<armJoints>(12);
    }
    for (std::size_t index = 0; index < 4; ++index) {
      mpcDesContactForces_[index] = centroidal_model::getContactForces(optimizedInput, index, info);
    }
    mpcDesFootPositions_ = eeKinematics_->getPosition(optimizedState);
    mpcDesFootVelocities_ = eeKinematics_->getVelocity(optimizedState, optimizedInput);
    if (!velocity.allFinite() || !mpcDesBaseQuat_.coeffs().allFinite() ||
        !mpcDesBaseAngularVelocity_.allFinite()) return fail("Non-finite reconstructed reference");
    for (std::size_t index = 0; index < 4; ++index) {
      if (!mpcDesFootPositions_[index].allFinite() || !mpcDesFootVelocities_[index].allFinite()) {
        return fail("Non-finite reconstructed foot reference");
      }
    }
  } catch (const std::exception& error) {
    return fail(error.what());
  }
  evaluatedPolicy_ = true;
  return PolicyStatus::Ready;
}

void PlannerInterface::updateVisualization(const SystemObservation&) {
  if (visualization_ && activePolicy_) {
    const auto& policy = coupledPolicy_ ? *coupledPolicy_ : mpcMrtInterface_->getPolicy();
    visualization_->update(policy, mpcDesFootPositions_, mpcDesContactForces_, plannedMode_);
  }
}
}  // namespace wolf_planner

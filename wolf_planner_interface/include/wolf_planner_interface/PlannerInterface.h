/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <pinocchio/fwd.hpp>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include "wolf_planner_interface/LeggedInterface.h"
#include "wolf_planner_interface/SafetyChecker.h"

namespace wolf_planner {
using namespace ocs2;
using namespace legged_robot;
class CommandInterface;
class PlannerVisualization;

/** Shared asynchronous SQP runtime. ROS 2 commands and visualization are local adapters. */
class PlannerInterface {
 public:
  enum class PolicyStatus { Waiting, Ready, Failed };
  PlannerInterface() = default;
  virtual ~PlannerInterface();
  PlannerInterface(const PlannerInterface&) = delete;
  PlannerInterface& operator=(const PlannerInterface&) = delete;
  bool setup(const rclcpp::Node::SharedPtr& node, const std::string& taskFile,
             const std::string& urdfFile, const std::string& referenceFile, bool verbose = true);
  void setupMrt();
  void starting(const SystemObservation& observation);
  void stopping();
  /** Rearm only after the owning node observes the controller leave ACTIVE. */
  void clearFailure();
  bool isRunning() const { return plannerRunning_.load(); }
  bool hasFailed() const { return failed_.load(); }
  PolicyStatus updatePolicy(SystemObservation& observation);
  void updateVisualization(const SystemObservation& observation);
  std::shared_ptr<LeggedInterface> getLeggedInterface() const { return leggedInterface_; }
  std::shared_ptr<MPC_BASE> getMpc() const { return mpc_; }
  const std::vector<vector3_t>& getDesiredContactForces() const { return mpcDesContactForces_; }
  const std::vector<vector3_t>& getDesiredFootPositions() const { return mpcDesFootPositions_; }
  const std::vector<vector3_t>& getDesiredFootVelocities() const { return mpcDesFootVelocities_; }
  const Eigen::Quaterniond& getDesiredBaseQuaternion() const { return mpcDesBaseQuat_; }
  const vector3_t& getDesiredBasePosition() const { return mpcDesBasePosition_; }
  const vector3_t& getDesiredBaseLinearVelocity() const { return mpcDesBaseLinearVelocity_; }
  /** World-frame angular velocity, converted from Pinocchio ZYX coordinate rates. */
  const vector3_t& getDesiredBaseAngularVelocity() const { return mpcDesBaseAngularVelocity_; }
  /** Actuated coordinates only; the floating base is excluded. */
  const vector_t& getDesiredJointPositions() const { return mpcDesJointPositions_; }
  const vector_t& getDesiredJointVelocities() const { return mpcDesJointVelocities_; }
  const std::vector<std::string>& getJointNames() const { return jointNames_; }
  const std::string& getWorldFrame() const { return worldFrame_; }
  std::size_t getPlannedMode() const { return plannedMode_; }
  void setTopicPrefix(const std::string& value) { topicPrefix_ = value; }

 protected:
  virtual void setupLeggedInterface(const std::string& taskFile, const std::string& urdfFile,
                                    const std::string& referenceFile, bool verbose) = 0;
  virtual void setupSynchronizedModules() {}
  rclcpp::Node::SharedPtr nodeHandle_;
  std::string topicPrefix_ = "wolf_planner";
  std::shared_ptr<MPC_BASE> mpc_;
  std::shared_ptr<LeggedInterface> leggedInterface_;

 private:
  void setupPinocchioKinematics();
  void runMpc();
  void shutdownWorker();
  void reportMpcTiming();
  PolicyStatus fail(const std::string& reason);
  std::string worldFrame_;
  std::shared_ptr<CentroidalModelPinocchioMapping> pinocchioMapping_;
  std::shared_ptr<PinocchioEndEffectorKinematics> eeKinematics_;
  std::shared_ptr<SafetyChecker> safetyChecker_;
  std::shared_ptr<MPC_MRT_Interface> mpcMrtInterface_;
  std::shared_ptr<CommandInterface> commands_;
  std::shared_ptr<PlannerVisualization> visualization_;
  std::vector<vector3_t> mpcDesContactForces_, mpcDesFootPositions_, mpcDesFootVelocities_;
  vector_t mpcDesJointPositions_, mpcDesJointVelocities_;
  Eigen::Quaterniond mpcDesBaseQuat_ = Eigen::Quaterniond::Identity();
  vector3_t mpcDesBasePosition_ = vector3_t::Zero();
  vector3_t mpcDesBaseLinearVelocity_ = vector3_t::Zero();
  vector3_t mpcDesBaseAngularVelocity_ = vector3_t::Zero();
  std::vector<std::string> jointNames_;
  std::size_t plannedMode_ = ModeNumber::STANCE;
  std::atomic_bool plannerRunning_{false}, threadRunning_{false}, failed_{false};
  std::mutex workerMutex_;
  std::condition_variable workerCondition_;
  std::thread mpcThread_;
  double timeOffset_ = 0;
  double lastObservationTime_ = 0;
  bool activePolicy_ = false;
  std::optional<ocs2::PrimalSolution> coupledPolicy_;
  std::chrono::steady_clock::time_point coupledPolicyReceived_;
  std::size_t coupledPoliciesAccepted_ = 0;
  std::size_t coupledPoliciesRejected_ = 0;
  bool profileMpcTiming_ = false;
  using TimingClock = std::chrono::steady_clock;
  struct MpcTimingSample {
    TimingClock::time_point started;
    TimingClock::time_point finished;
  };
  std::vector<MpcTimingSample> mpcTimingSamples_;
  std::string mpcTimingTracePath_;
  std::size_t mpcTimingSession_ = 0;
  std::size_t mpcUpdateCount_ = 0;
  std::size_t mpcDeadlineMisses_ = 0;
  double mpcMaximumUpdateMs_ = 0.0;
  double mpcMaximumStartIntervalMs_ = 0.0;
  TimingClock::time_point mpcPreviousStart_;
  bool evaluatedPolicy_ = false;
};
}  // namespace wolf_planner

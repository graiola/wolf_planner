/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <chrono>
#include <map>
#include <mutex>
#include <optional>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <ocs2_legged_robot/gait/GaitSchedule.h>
#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>
#include <ocs2_oc/synchronized_module/ReferenceManagerInterface.h>
#include "wolf_planner_interface/VelocityGaitPolicy.h"

namespace wolf_planner {

/** ROS transport terminates here; the solver only consumes buffered references. */
class CommandInterface final : public ocs2::SolverSynchronizedModule {
 public:
  CommandInterface(const rclcpp::Node::SharedPtr& node,
                   std::shared_ptr<ocs2::ReferenceManagerInterface> referenceManager,
                   std::shared_ptr<ocs2::legged_robot::GaitSchedule> gaitSchedule,
                   const std::string& referenceFile, const std::string& gaitFile,
                   const std::string& topicPrefix, const std::string& worldFrame,
                   std::size_t jointCount, double horizon, std::size_t armJointCount = 0);

  void setObservation(const ocs2::SystemObservation& observation);
  /** Called while the MPC worker is stopped, before starting a new time epoch. */
  void reset(const ocs2::SystemObservation& observation);
  void disable();
  void preSolverRun(ocs2::scalar_t initTime, ocs2::scalar_t finalTime,
                    const ocs2::vector_t& state,
                    const ocs2::ReferenceManagerInterface& referenceManager) override;
  void postSolverRun(const ocs2::PrimalSolution&) override {}

 private:
  void velocityCallback(const geometry_msgs::msg::Twist::ConstSharedPtr& message);
  void goalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& message);
  void gaitCallback(const std_msgs::msg::String::ConstSharedPtr& message);
  ocs2::TargetTrajectories velocityTarget(const ocs2::vector_t& velocity,
                                         const ocs2::SystemObservation& observation) const;
  ocs2::TargetTrajectories poseTarget(const ocs2::vector_t& pose,
                                     const ocs2::SystemObservation& observation,
                                     double duration) const;
  void loadGaits(const std::string& gaitFile);
  /** Caller owns mutex_; only solver-boundary code mutates the gait schedule. */
  void selectVelocityGait(bool moving);

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<ocs2::ReferenceManagerInterface> referenceManager_;
  std::shared_ptr<ocs2::legged_robot::GaitSchedule> gaitSchedule_;
  tf2_ros::Buffer transformBuffer_;
  tf2_ros::TransformListener transformListener_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocitySubscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goalSubscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gaitSubscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr gaitListPublisher_;
  std::string worldFrame_;
  double horizon_;
  double comHeight_ = 0;
  double displacementVelocity_ = 0;
  double rotationVelocity_ = 0;
  double commandTimeout_;
  const std::size_t armJointCount_;
  ocs2::vector_t defaultJoints_;
  ocs2::ModeSchedule initialModeSchedule_;
  ocs2::legged_robot::ModeSequenceTemplate initialGait_{{0.0, 1.0}, {15}};
  std::map<std::string, ocs2::legged_robot::ModeSequenceTemplate> gaits_;
  std::optional<VelocityGaitPolicy> velocityGaitPolicy_;
  std::string velocityGait_, idleGait_, requestedGait_;
  std::mutex mutex_;
  ocs2::SystemObservation observation_;
  bool enabled_ = false;
  bool velocityActive_ = false;
  std::chrono::steady_clock::time_point lastVelocityCommand_;
  std::optional<ocs2::legged_robot::ModeSequenceTemplate> pendingGait_;
};

}  // namespace wolf_planner

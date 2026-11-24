/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#include "wolf_planner_interface/ros2/CommandInterface.h"
#include "wolf_planner_interface/ros2/Parameters.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <boost/property_tree/info_parser.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>

namespace wolf_planner {
namespace {

ocs2::legged_robot::ModeSequenceTemplate readGait(
    const boost::property_tree::ptree& tree, const std::string& name) {
  // Validate before constructing ModeSequenceTemplate: its upstream constructor asserts.
  const auto readList = [](const boost::property_tree::ptree& values) {
    std::vector<std::string> result;
    for (const auto& entry : values) {
      const auto expected = "[" + std::to_string(result.size()) + "]";
      if (entry.first != expected) throw std::invalid_argument("Duplicate or non-sequential gait index " + entry.first);
      result.push_back(entry.second.get_value<std::string>());
    }
    return result;
  };
  const auto times = readList(tree.get_child(name + ".switchingTimes"));
  const auto modes = readList(tree.get_child(name + ".modeSequence"));
  if (modes.empty() || times.size() != modes.size() + 1) throw std::invalid_argument("Gait dimensions do not match");
  std::vector<double> switchingTimes;
  std::vector<std::size_t> modeSequence;
  for (const auto& value : times) {
    std::size_t consumed = 0;
    const double time = std::stod(value, &consumed);
    if (consumed != value.size() || !std::isfinite(time) ||
        (switchingTimes.empty() ? time != 0.0 : time <= switchingTimes.back())) {
      throw std::invalid_argument("Gait times must begin at zero and strictly increase");
    }
    switchingTimes.push_back(time);
  }
  for (const auto& value : modes) {
    bool found = false;
    for (std::size_t mode = 0; mode < 16; ++mode) {
      if (ocs2::legged_robot::modeNumber2String(mode) == value) {
        modeSequence.push_back(mode);
        found = true;
        break;
      }
    }
    if (!found) throw std::invalid_argument("Unknown gait mode " + value);
  }
  return {std::move(switchingTimes), std::move(modeSequence)};
}

}  // namespace

CommandInterface::CommandInterface(const rclcpp::Node::SharedPtr& node,
    std::shared_ptr<ocs2::ReferenceManagerInterface> referenceManager,
    std::shared_ptr<ocs2::legged_robot::GaitSchedule> gaitSchedule,
    const std::string& referenceFile, const std::string& gaitFile,
    const std::string& topicPrefix, const std::string& worldFrame,
    std::size_t jointCount, double horizon)
    : node_(node), referenceManager_(std::move(referenceManager)), gaitSchedule_(std::move(gaitSchedule)),
      transformBuffer_(node->get_clock()), transformListener_(transformBuffer_), worldFrame_(worldFrame),
      horizon_(horizon), commandTimeout_(parameter(node, "command_timeout", 0.5)),
      defaultJoints_(ocs2::vector_t::Zero(jointCount)) {
  ocs2::loadData::loadCppDataType(referenceFile, "comHeight", comHeight_);
  ocs2::loadData::loadCppDataType(referenceFile, "targetDisplacementVelocity", displacementVelocity_);
  ocs2::loadData::loadCppDataType(referenceFile, "targetRotationVelocity", rotationVelocity_);
  ocs2::loadData::loadEigenMatrix(referenceFile, "defaultJointState", defaultJoints_);
  if (!std::isfinite(comHeight_) || comHeight_ <= 0 || !defaultJoints_.allFinite() ||
      !std::isfinite(displacementVelocity_) || displacementVelocity_ <= 0 ||
      !std::isfinite(rotationVelocity_) || rotationVelocity_ <= 0 ||
      !std::isfinite(horizon_) || horizon_ <= 0 || !std::isfinite(commandTimeout_) || commandTimeout_ <= 0) {
    throw std::invalid_argument("Invalid target trajectory parameters");
  }
  initialModeSchedule_ = ocs2::legged_robot::loadModeSchedule(referenceFile, "initialModeSchedule", false);
  boost::property_tree::ptree referenceTree;
  boost::property_tree::read_info(referenceFile, referenceTree);
  initialGait_ = readGait(referenceTree, "defaultModeSequenceTemplate");
  loadGaits(gaitFile);
  velocitySubscription_ = node->create_subscription<geometry_msgs::msg::Twist>(topicPrefix + "/twist", 1,
      std::bind(&CommandInterface::velocityCallback, this, std::placeholders::_1));
  goalSubscription_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(topicPrefix + "/goal", 1,
      std::bind(&CommandInterface::goalCallback, this, std::placeholders::_1));
  gaitSubscription_ = node->create_subscription<std_msgs::msg::String>(topicPrefix + "/gait", 1,
      std::bind(&CommandInterface::gaitCallback, this, std::placeholders::_1));
  gaitListPublisher_ = node->create_publisher<std_msgs::msg::String>(topicPrefix + "/available_gaits",
      rclcpp::QoS(1).transient_local());
  std_msgs::msg::String list;
  for (const auto& item : gaits_) list.data += (list.data.empty() ? "" : ", ") + item.first;
  gaitListPublisher_->publish(list);
}

void CommandInterface::loadGaits(const std::string& gaitFile) {
  if (gaitFile.empty()) {
    gaits_.emplace("stance", ocs2::legged_robot::ModeSequenceTemplate({0.0, 1.0}, {15}));
    return;
  }
  boost::property_tree::ptree tree;
  boost::property_tree::read_info(gaitFile, tree);
  for (const auto& entry : tree.get_child("list")) {
    const auto name = entry.second.get_value<std::string>();
    try {
      gaits_.emplace(name, readGait(tree, name));
    } catch (const std::exception& error) {
      RCLCPP_WARN(node_->get_logger(), "Ignoring invalid gait '%s': %s", name.c_str(), error.what());
    }
  }
  if (gaits_.empty()) throw std::invalid_argument("No valid gait is available in " + gaitFile);
}

void CommandInterface::setObservation(const ocs2::SystemObservation& observation) {
  std::lock_guard<std::mutex> lock(mutex_);
  observation_ = observation;
}

void CommandInterface::reset(const ocs2::SystemObservation& observation) {
  std::lock_guard<std::mutex> lock(mutex_);
  observation_ = observation;
  enabled_ = true;
  velocityActive_ = false;
  pendingGait_.reset();
  gaitSchedule_->setModeSchedule(initialModeSchedule_);
  const double start = initialModeSchedule_.eventTimes.empty() ? 0.0 : initialModeSchedule_.eventTimes.back();
  gaitSchedule_->insertModeSequenceTemplate(initialGait_, start, start + 2.0 * horizon_);
}

void CommandInterface::disable() {
  std::lock_guard<std::mutex> lock(mutex_);
  enabled_ = false;
  velocityActive_ = false;
  pendingGait_.reset();
}

void CommandInterface::preSolverRun(ocs2::scalar_t initTime, ocs2::scalar_t finalTime,
    const ocs2::vector_t&, const ocs2::ReferenceManagerInterface&) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_) return;
  if (pendingGait_) {
    gaitSchedule_->insertModeSequenceTemplate(*pendingGait_, finalTime, finalTime + finalTime - initTime);
    pendingGait_.reset();
  }
  if (velocityActive_ && std::chrono::duration<double>(
      std::chrono::steady_clock::now() - lastVelocityCommand_).count() > commandTimeout_) {
    referenceManager_->setTargetTrajectories(velocityTarget(ocs2::vector_t::Zero(4), observation_));
    velocityActive_ = false;
  }
}

ocs2::TargetTrajectories CommandInterface::poseTarget(const ocs2::vector_t& pose,
    const ocs2::SystemObservation& observation, double duration) const {
  auto currentPose = ocs2::vector_t(observation.state.segment<6>(6));
  currentPose(2) = comHeight_;
  currentPose.tail<2>().setZero();
  ocs2::vector_array_t states(2, ocs2::vector_t::Zero(observation.state.size()));
  states[0] << ocs2::vector_t::Zero(6), currentPose, defaultJoints_;
  states[1] << ocs2::vector_t::Zero(6), pose, defaultJoints_;
  return {{observation.time, observation.time + std::max(duration, 1e-3)}, std::move(states),
          ocs2::vector_array_t(2, ocs2::vector_t::Zero(observation.input.size()))};
}

ocs2::TargetTrajectories CommandInterface::velocityTarget(const ocs2::vector_t& velocity,
    const ocs2::SystemObservation& observation) const {
  const Eigen::Vector3d angles = observation.state.segment<3>(9);
  const Eigen::Vector3d worldVelocity = ocs2::getRotationMatrixFromZyxEulerAngles(angles) * velocity.head<3>();
  ocs2::vector_t pose = observation.state.segment<6>(6);
  pose.head<3>() += worldVelocity * horizon_;
  pose(2) = comHeight_ + worldVelocity(2) * horizon_;
  pose(3) += velocity(3) * horizon_;
  pose.tail<2>().setZero();
  auto result = poseTarget(pose, observation, horizon_);
  result.stateTrajectory[0].head<3>() = worldVelocity;
  result.stateTrajectory[1].head<3>() = worldVelocity;
  return result;
}

void CommandInterface::velocityCallback(const geometry_msgs::msg::Twist::ConstSharedPtr& message) {
  ocs2::vector_t velocity(4);
  velocity << message->linear.x, message->linear.y, message->linear.z, message->angular.z;
  if (!velocity.allFinite()) {
    RCLCPP_WARN(node_->get_logger(), "Ignoring non-finite velocity command");
    return;
  }
  // geometry_msgs/Twist uses m/s and rad/s; reference.info limits are not a second scaling factor.
  const double speed = velocity.head<3>().norm();
  if (speed > displacementVelocity_) velocity.head<3>() *= displacementVelocity_ / speed;
  velocity(3) = std::clamp(velocity(3), -rotationVelocity_, rotationVelocity_);
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_) return;
  referenceManager_->setTargetTrajectories(velocityTarget(velocity, observation_));
  lastVelocityCommand_ = std::chrono::steady_clock::now();
  velocityActive_ = velocity.squaredNorm() > 0.0;
}

void CommandInterface::goalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& message) {
  if (message->header.frame_id.empty()) {
    RCLCPP_WARN(node_->get_logger(), "Ignoring goal without a frame_id");
    return;
  }
  geometry_msgs::msg::PoseStamped goal;
  try {
    goal = message->header.frame_id == worldFrame_ ? *message : transformBuffer_.transform(*message, worldFrame_);
  } catch (const tf2::TransformException& error) {
    RCLCPP_WARN(node_->get_logger(), "Ignoring goal without a valid transform: %s", error.what());
    return;
  }
  const auto& q = goal.pose.orientation;
  Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
  if (!orientation.coeffs().allFinite() || orientation.norm() < 1e-8 ||
      !std::isfinite(goal.pose.position.x) || !std::isfinite(goal.pose.position.y)) return;
  orientation.normalize();
  const auto rotation = orientation.toRotationMatrix();
  const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_) return;
  ocs2::vector_t pose(6);
  const double yawDelta = std::remainder(yaw - observation_.state(9), 2.0 * std::acos(-1.0));
  pose << goal.pose.position.x, goal.pose.position.y, comHeight_, observation_.state(9) + yawDelta, 0.0, 0.0;
  const double distance = (pose.head<2>() - observation_.state.segment<2>(6)).norm();
  const double duration = std::max(distance / displacementVelocity_, std::abs(yawDelta) / rotationVelocity_);
  referenceManager_->setTargetTrajectories(poseTarget(pose, observation_, duration));
  velocityActive_ = false;
}

void CommandInterface::gaitCallback(const std_msgs::msg::String::ConstSharedPtr& message) {
  const auto found = gaits_.find(message->data);
  if (found == gaits_.end()) {
    RCLCPP_WARN(node_->get_logger(), "Unknown gait '%s'; see available_gaits topic", message->data.c_str());
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (enabled_) pendingGait_ = found->second;
}

}  // namespace wolf_planner

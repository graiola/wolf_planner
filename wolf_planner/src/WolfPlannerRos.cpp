/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#include <pinocchio/fwd.hpp>
#include "wolf_planner/WolfPlannerRos.h"
#include "wolf_planner/MpcObservationConversions.h"
#include "wolf_planner_interface/ContactMode.h"
#include "wolf_planner_interface/ros2/Parameters.h"
#include <filesystem>
#include <set>
#include <stdexcept>

namespace wolf_planner {
namespace {
using CoupledObservation = wolf_msgs::msg::LocoManipulationObservation;
void setVector(const Eigen::Vector3d& value, geometry_msgs::msg::Vector3& message) {
  message.x = value.x(); message.y = value.y(); message.z = value.z();
}
void setPosition(const Eigen::Vector3d& value, geometry_msgs::msg::Point& message) {
  message.x = value.x(); message.y = value.y(); message.z = value.z();
}
double elapsed(std::chrono::steady_clock::time_point since) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
}
std::string inNamespace(const rclcpp::Node::SharedPtr& node, const std::string& name) {
  if (!name.empty() && name.front() == '/') return name;
  const std::string ns = node->get_namespace();
  return (ns == "/" ? "" : ns) + "/" + name;
}
std::string names(const std::vector<std::string>& values) {
  std::string text = "[";
  for (const auto& value : values) text += (text.size() == 1 ? "" : ", ") + value;
  return text + "]";
}
}  // namespace

WolfPlannerRos::WolfPlannerRos(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {}
WolfPlannerRos::~WolfPlannerRos() {
  if (watchdog_) watchdog_->cancel();
  if (planner_) planner_->stopping();
  // Plugin instances must be destroyed before their ClassLoader unloads the library.
  planner_.reset();
}

bool WolfPlannerRos::init() {
  const auto requiredFile = [this](const std::string& name) {
    const auto path = parameter(node_, name, std::string{});
    if (path.empty() || !std::filesystem::is_regular_file(path)) throw std::invalid_argument(name + " must identify an existing file");
    return path;
  };
  const auto taskFile = requiredFile("task_file");
  const auto urdfFile = requiredFile("urdf_file");
  const auto referenceFile = requiredFile("reference_file");
  const auto plannerType = parameter(node_, "planner_type", std::string("default"));
  if (plannerType != "default" && plannerType != "adaptive") {
    throw std::invalid_argument("planner_type must be default or adaptive; perceptive requires a separate terrain ROS 2 migration");
  }
  const auto topicPrefix = parameter(node_, "topic_prefix", std::string("wolf_planner"));
  controllerPrefix_ = parameter(node_, "controller_prefix", std::string("wolf_controller"));
  if (topicPrefix.empty() || controllerPrefix_.empty()) throw std::invalid_argument("Topic prefixes must be nonempty");
  autostart_ = parameter(node_, "autostart", false);
  observationTimeout_ = parameter(node_, "observation_timeout", 0.25);
  stateTimeout_ = parameter(node_, "controller_state_timeout", 1.0);
  startupTimeout_ = parameter(node_, "startup_timeout", 10.0);
  autostartDelay_ = parameter(node_, "autostart_delay", 0.2);
  for (double timeout : {observationTimeout_, stateTimeout_, startupTimeout_, autostartDelay_}) {
    if (!std::isfinite(timeout) || timeout <= 0) throw std::invalid_argument("Timeouts and autostart_delay must be finite and positive");
  }
  plannerLoader_ = std::make_shared<pluginlib::ClassLoader<PlannerInterface>>("wolf_planner_interface", "wolf_planner::PlannerInterface");
  planner_ = plannerLoader_->createSharedInstance(plannerType == "default" ? "wolf_planner::DefaultPlanner" : "wolf_planner::AdaptivePlanner");
  planner_->setTopicPrefix(topicPrefix);
  planner_->setup(node_, taskFile, urdfFile, referenceFile, parameter(node_, "verbose", false));
  coupledProfile_ = planner_->getLeggedInterface()->usesSpotKinovaModel();
  planner_->setupMrt();
  contactNames_ = planner_->getLeggedInterface()->modelSettings().contactNames3DoF;
  const auto tasks = parameter(node_, "foot_reference_tasks", std::vector<std::string>{"lf_foot", "lh_foot", "rf_foot", "rh_foot"});
  if (tasks.size() != 4 || std::set<std::string>(tasks.begin(), tasks.end()).size() != 4) {
    throw std::invalid_argument("foot_reference_tasks must contain four unique LF,LH,RF,RH task IDs");
  }
  const auto references = controllerPrefix_ + "/reference/";
  if (coupledProfile_) {
    const auto prefix = controllerPrefix_ + "/loco_manipulation/";
    coupledPolicyPublisher_ = node_->create_publisher<wolf_msgs::msg::LocoManipulationPolicy>(prefix + "policy", 1);
    coupledObservationSubscription_ = node_->create_subscription<CoupledObservation>(
        prefix + "observation", rclcpp::SensorDataQoS().keep_last(1),
        [this](const CoupledObservation& message) { coupledObservationCallback(message); });
    coupledToolTarget_ = node_->create_subscription<geometry_msgs::msg::PointStamped>(
        topicPrefix + "/tool_target", rclcpp::QoS(1),
        [this](const geometry_msgs::msg::PointStamped& message) {
          if (currentMode_ != "EXT" || faulted_ || !policyReady_) return;
          const bool baseRelative = message.header.frame_id == "base_link";
          if (!baseRelative && message.header.frame_id != planner_->getWorldFrame()) return;
          if (message.header.stamp.sec < 0 || message.header.stamp.nanosec >= 1'000'000'000u) return;
          const rclcpp::Time stamp(message.header.stamp, node_->get_clock()->get_clock_type());
          const auto age = (node_->now() - stamp).seconds();
          if (stamp.nanoseconds() <= lastToolCommandNs_ || age < 0.0 || age > observationTimeout_) return;
          const Eigen::Vector3d target(message.point.x, message.point.y, message.point.z);
          if (!planner_->getLeggedInterface()->setToolTarget(coupledMeasuredState_, target, baseRelative)) {
            RCLCPP_WARN(node_->get_logger(), "Rejected coupled tool target outside the bounded measured workspace");
            return;
          }
          lastToolCommandNs_ = stamp.nanoseconds();
        });
    coupledToolCancel_ = node_->create_service<std_srvs::srv::Trigger>(
        topicPrefix + "/cancel_tool_target",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          response->success = currentMode_ == "EXT" && !faulted_ && policyReady_ &&
                              planner_->getLeggedInterface()->holdMeasuredToolPosition(coupledMeasuredState_);
          response->message = response->success ? "Holding measured tool position" : "No active coupled policy";
          if (response->success) lastToolCommandNs_ = node_->now().nanoseconds();
        });
  } else {
    for (std::size_t index = 0; index < tasks.size(); ++index) {
      if (tasks[index].empty()) throw std::invalid_argument("Empty foot task ID");
      forcePublishers_[index] = node_->create_publisher<wolf_msgs::msg::Wrench>(references + tasks[index] + "_wrench", 1);
      footPublishers_[index] = node_->create_publisher<wolf_msgs::msg::Cartesian>(references + tasks[index], 1);
    }
    basePublisher_ = node_->create_publisher<wolf_msgs::msg::Cartesian>(
        references + parameter(node_, "base_reference_task", std::string("waist")), 1);
    posturalPublisher_ = node_->create_publisher<wolf_msgs::msg::Postural>(references + "postural", 1);
    contactPublisher_ = node_->create_publisher<wolf_msgs::msg::ContactForces>(references + "contacts", 1);
    observationPublisher_ = node_->create_publisher<wolf_msgs::msg::MpcObservation>(topicPrefix + "/mpc_observation", 1);
    observationSubscription_ = node_->create_subscription<wolf_msgs::msg::MpcObservation>(controllerPrefix_ + "/mpc_observation",
        rclcpp::SensorDataQoS().keep_last(1),
        [this](const wolf_msgs::msg::MpcObservation& message) { observationCallback(message); });
  }
  controllerStateSubscription_ = node_->create_subscription<wolf_msgs::msg::ControllerState>(controllerPrefix_ + "/controller_state",
      rclcpp::QoS(1), std::bind(&WolfPlannerRos::controllerStateCallback, this, std::placeholders::_1));
  controlModeClient_ = node_->create_client<wolf_msgs::srv::String>(controllerPrefix_ + "/set_control_mode");
  parameterClient_ = std::make_shared<rclcpp::AsyncParametersClient>(node_,
      inNamespace(node_, parameter(node_, "controller_node", std::string("wolf_controller"))));
  watchdog_ = node_->create_wall_timer(std::chrono::milliseconds(50), std::bind(&WolfPlannerRos::checkWatchdog, this));
  RCLCPP_INFO(node_->get_logger(), "ROS 2 %s planner ready; waiting for ACTIVE controller and matching MPC name contract", plannerType.c_str());
  return true;
}

void WolfPlannerRos::controllerStateCallback(const wolf_msgs::msg::ControllerState::ConstSharedPtr& message) {
  lastControllerState_ = std::chrono::steady_clock::now();
  if (coupledProfile_ && currentMode_ == "EXT" && message->current_mode != "EXT") {
    planner_->getLeggedInterface()->holdMeasuredToolPosition(coupledMeasuredState_);
  }
  currentMode_ = message->current_mode;
  const bool active = message->current_state == "ACTIVE";
  if (active && !controllerRunning_) {
    controllerActivated_ = lastControllerState_;
    lastObservation_ = controllerActivated_;
    activatedStampNs_ = rclcpp::Time(message->header.stamp).nanoseconds();
  }
  if (!active && controllerRunning_) {
    ++generation_;
    planner_->stopping();
    planner_->clearFailure();
    faulted_ = false; autostartAttempted_ = false; controlModePending_ = false; policyReady_ = false;
    contractValidated_ = false; contractPending_ = false;
    coupledEpoch_ = 0;
    coupledSequence_ = 0;
    lastToolCommandNs_ = 0;
    coupledMeasuredState_.resize(0);
  }
  controllerRunning_ = active;
}

void WolfPlannerRos::checkControllerContract() {
  if (contractValidated_ || contractPending_ || faulted_ || !controllerRunning_ || !parameterClient_->service_is_ready()) return;
  contractPending_ = true;
  const auto generation = generation_;
  std::vector<std::string> requested{"mpc_joint_names", "mpc_contact_names", "mpc_contract_version", "mpc_world_frame"};
  if (coupledProfile_) requested.push_back("mpc_contract_profile");
  parameterClient_->get_parameters(requested,
      [this, generation](std::shared_future<std::vector<rclcpp::Parameter>> future) {
    if (generation != generation_) return;
    contractPending_ = false;
    try {
      const auto parameters = future.get();
      const auto version = coupledProfile_ ? CoupledObservation::VERSION : 2;
      if (parameters.size() != (coupledProfile_ ? 5u : 4u) || parameters[2].as_int() != version ||
          (coupledProfile_ && parameters[4].as_string() != CoupledObservation::PROFILE)) {
        throw std::runtime_error("Controller MPC profile or version does not match the planner");
      }
      const auto joints = parameters[0].as_string_array();
      const auto contacts = parameters[1].as_string_array();
      if (joints != planner_->getJointNames()) throw std::runtime_error(
          "Controller MPC joint order " + names(joints) + " does not match planner " + names(planner_->getJointNames()));
      if (contacts != contactNames_) throw std::runtime_error(
          "Controller MPC contact order " + names(contacts) + " does not match planner " + names(contactNames_));
      if (parameters[3].as_string() != planner_->getWorldFrame()) throw std::runtime_error(
          "Controller MPC frame '" + parameters[3].as_string() + "' does not match planning_frame '" + planner_->getWorldFrame() + "'");
      contractValidated_ = true;
      RCLCPP_INFO(node_->get_logger(), "Validated controller MPC joint and contact ordering");
    } catch (const std::exception& error) {
      fault(error.what());
    }
  });
}

void WolfPlannerRos::coupledObservationCallback(const CoupledObservation& message) {
  if (!controllerRunning_ || faulted_ || !contractValidated_) return;
  if (message.header.stamp.sec < 0 || message.header.stamp.nanosec >= 1'000'000'000u) {
    fault("Invalid coupled MPC observation timestamp");
    return;
  }
  if (rclcpp::Time(message.header.stamp).nanoseconds() < activatedStampNs_) return;
  if (message.version != CoupledObservation::VERSION || message.profile != CoupledObservation::PROFILE ||
      message.header.frame_id != planner_->getWorldFrame() || message.epoch == 0) {
    fault("Invalid coupled MPC observation profile, frame or epoch");
    return;
  }
  if (coupledEpoch_ != 0 && coupledEpoch_ != message.epoch) {
    fault("Coupled MPC observation changed epoch while the controller was active");
    return;
  }
  coupledEpoch_ = message.epoch;
  coupledObservationHeader_ = message.header;
  observationCallback(message.observation);
}

void WolfPlannerRos::observationCallback(const wolf_msgs::msg::MpcObservation& message) {
  lastObservation_ = std::chrono::steady_clock::now();
  if (!controllerRunning_ || faulted_ || !contractValidated_) return;
  const auto& info = planner_->getLeggedInterface()->getCentroidalModelInfo();
  if (!mpc_observation_conversions::validMessage(message, info.stateDim, info.inputDim)) {
    fault("Malformed MPC observation: check dimensions, finite values and contact mode; use the matching ROS 2 controller revision");
    return;
  }
  auto observation = mpc_observation_conversions::readMessage(message);
  if (coupledProfile_) coupledMeasuredState_ = observation.state;
  try {
    if (!planner_->isRunning()) {
      if (planner_->hasFailed()) { fault("MPC worker failed"); return; }
      planner_->starting(observation);
      plannerStarted_ = std::chrono::steady_clock::now();
    }
    const auto result = planner_->updatePolicy(observation);
    if (result == PlannerInterface::PolicyStatus::Failed) { fault("MPC policy validation failed"); return; }
    if (result == PlannerInterface::PolicyStatus::Waiting) return;
    if (!referenceConsumersReady()) {
      if (policyReady_ || currentMode_ == "EXT") { fault("A required controller reference subscriber is missing"); return; }
      return;  // Startup watchdog bounds this wait; do not renew a partial reference stream.
    }
    publishReferences(observation);
    if (!policyReady_) firstPolicy_ = std::chrono::steady_clock::now();
    policyReady_ = true;
    if (autostart_ && !autostartAttempted_) {
      // Observed adoption is authoritative even if the admission response is
      // delayed. Otherwise a lost response could time out an already active MPC.
      if (currentMode_ == "EXT") {
        autostartAttempted_ = true;
      } else if (!controlModePending_ && elapsed(firstPolicy_) >= autostartDelay_ &&
                 elapsed(lastModeRequest_) >= 0.2) {
        requestControlMode(coupledProfile_ ? "LOCO_MANIPULATION" : "MPC");
      }
    }
    planner_->updateVisualization(observation);
  } catch (const std::exception& error) {
    fault(error.what());
  }
}

void WolfPlannerRos::publishReferences(const ocs2::SystemObservation& observation) {
  if (coupledProfile_) {
    wolf_msgs::msg::LocoManipulationPolicy policy;
    policy.header = coupledObservationHeader_;
    policy.version = CoupledObservation::VERSION;
    policy.profile = CoupledObservation::PROFILE;
    policy.epoch = coupledEpoch_;
    policy.sequence = ++coupledSequence_;
    const auto& quaternion = planner_->getDesiredBaseQuaternion();
    policy.base_pose.orientation.x = quaternion.x();
    policy.base_pose.orientation.y = quaternion.y();
    policy.base_pose.orientation.z = quaternion.z();
    policy.base_pose.orientation.w = quaternion.w();
    setPosition(planner_->getDesiredBasePosition(), policy.base_pose.position);
    setVector(planner_->getDesiredBaseLinearVelocity(), policy.base_twist.linear);
    setVector(planner_->getDesiredBaseAngularVelocity(), policy.base_twist.angular);
    policy.contact = decodeContactMode(planner_->getPlannedMode());
    for (std::size_t foot = 0; foot < policy.contact.size(); ++foot) {
      setPosition(planner_->getDesiredFootPositions()[foot], policy.foot_position[foot]);
      setVector(planner_->getDesiredFootVelocities()[foot], policy.foot_velocity[foot]);
      setVector(planner_->getDesiredContactForces()[foot], policy.contact_force[foot]);
    }
    const auto& position = planner_->getDesiredJointPositions();
    const auto& velocity = planner_->getDesiredJointVelocities();
    for (std::size_t joint = 0; joint < policy.joint_position.size(); ++joint) {
      policy.joint_position[joint] = position[joint];
      policy.joint_velocity[joint] = velocity[joint];
    }
    coupledPolicyPublisher_->publish(policy);
    return;
  }
  std_msgs::msg::Header header;
  header.stamp = node_->now();
  header.frame_id = planner_->getWorldFrame();
  const auto& forces = planner_->getDesiredContactForces();
  const auto& positions = planner_->getDesiredFootPositions();
  const auto& velocities = planner_->getDesiredFootVelocities();
  for (std::size_t index = 0; index < 4; ++index) {
    wolf_msgs::msg::Wrench wrench;
    wrench.header = header;
    setVector(forces[index], wrench.wrench.force);
    forcePublishers_[index]->publish(wrench);
    wolf_msgs::msg::Cartesian foot;
    foot.header = header;
    setPosition(positions[index], foot.pose.position);
    foot.pose.orientation.w = 1.0;
    setVector(velocities[index], foot.twist.linear);
    footPublishers_[index]->publish(foot);
  }
  wolf_msgs::msg::Cartesian base;
  base.header = header;
  setPosition(planner_->getDesiredBasePosition(), base.pose.position);
  const auto& rotation = planner_->getDesiredBaseQuaternion();
  base.pose.orientation.x = rotation.x(); base.pose.orientation.y = rotation.y();
  base.pose.orientation.z = rotation.z(); base.pose.orientation.w = rotation.w();
  setVector(planner_->getDesiredBaseLinearVelocity(), base.twist.linear);
  setVector(planner_->getDesiredBaseAngularVelocity(), base.twist.angular);
  basePublisher_->publish(base);
  wolf_msgs::msg::Postural postural;
  postural.header = header;
  postural.name = planner_->getJointNames();
  const auto& joints = planner_->getDesiredJointPositions();
  const auto& jointVelocities = planner_->getDesiredJointVelocities();
  postural.positions.assign(joints.data(), joints.data() + joints.size());
  postural.velocities.assign(jointVelocities.data(), jointVelocities.data() + jointVelocities.size());
  posturalPublisher_->publish(postural);
  wolf_msgs::msg::ContactForces contacts;
  contacts.header = header;
  contacts.name = contactNames_;
  const auto flags = decodeContactMode(planner_->getPlannedMode());
  contacts.des_contact.assign(flags.begin(), flags.end());
  contacts.des_contact_forces.resize(4);
  contacts.contact_positions.resize(4);
  for (std::size_t index = 0; index < 4; ++index) {
    setVector(forces[index], contacts.des_contact_forces[index].force);
    setVector(positions[index], contacts.contact_positions[index]);
  }
  // All channels share a stamp. DDS topics are asynchronous; controller-side guards
  // must check individual references before accepting the support schedule.
  contactPublisher_->publish(contacts);
  observationPublisher_->publish(mpc_observation_conversions::createMessage(observation));
}

bool WolfPlannerRos::referenceConsumersReady() const {
  const auto matched = [](const auto& publisher) { return publisher->get_subscription_count() > 0; };
  if (coupledProfile_) return matched(coupledPolicyPublisher_);
  if (!matched(basePublisher_) || !matched(posturalPublisher_) || !matched(contactPublisher_)) return false;
  for (std::size_t index = 0; index < 4; ++index) {
    if (!matched(forcePublishers_[index]) || !matched(footPublishers_[index])) return false;
  }
  return true;
}

void WolfPlannerRos::checkWatchdog() {
  if (!controllerRunning_ || faulted_) return;
  checkControllerContract();
  if (elapsed(lastControllerState_) > stateTimeout_) { fault("Controller state stream timed out"); return; }
  if (!contractValidated_) {
    if (elapsed(controllerActivated_) > startupTimeout_) fault("Timed out validating controller MPC name parameters");
    return;
  }
  if (planner_->hasFailed()) { fault("MPC worker failed"); return; }
  if (elapsed(lastObservation_) > observationTimeout_) { fault("Controller observation stream timed out"); return; }
  if (planner_->isRunning() && !policyReady_ && elapsed(plannerStarted_) > startupTimeout_) {
    fault("Timed out waiting for the initial MPC policy and all reference subscribers");
    return;
  }
  if (autostart_ && policyReady_ && !autostartAttempted_ && elapsed(firstPolicy_) > startupTimeout_) {
    fault("Timed out waiting for the controller to accept EXT with a complete reference stream");
  }
}

void WolfPlannerRos::requestControlMode(const std::string& mode) {
  lastModeRequest_ = std::chrono::steady_clock::now();
  if (!controlModeClient_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
        "Controller mode service unavailable; could not request %s", mode.c_str());
    return;
  }
  const bool toExternal = mode == "MPC" || mode == "LOCO_MANIPULATION";
  if (toExternal) controlModePending_ = true;
  auto request = std::make_shared<wolf_msgs::srv::String::Request>();
  request->data = mode;
  const auto generation = generation_;
  controlModeClient_->async_send_request(request,
      [this, mode, toExternal, generation](rclcpp::Client<wolf_msgs::srv::String>::SharedFuture future) {
    if (generation != generation_) return;
    if (toExternal) controlModePending_ = false;
    try {
      // Service success acknowledges queue admission. Only controller-state
      // telemetry confirms that the control thread actually entered EXT; an
      // admitted request may still be rejected if references expire first.
      if (!future.get()->success) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
            "Controller has not accepted mode %s; startup retries are bounded by startup_timeout", mode.c_str());
      }
    } catch (const std::exception& error) {
      RCLCPP_ERROR(node_->get_logger(), "Controller mode request failed: %s", error.what());
    }
  });
}

void WolfPlannerRos::fault(const std::string& reason) {
  if (faulted_) return;
  faulted_ = true;
  ++generation_;  // Ignore completion callbacks from a preceding EXT request.
  policyReady_ = false;
  planner_->stopping();
  requestControlMode("WPG");
  RCLCPP_ERROR(node_->get_logger(), "%s. Planner latched stopped until the controller leaves ACTIVE.", reason.c_str());
}
}  // namespace wolf_planner

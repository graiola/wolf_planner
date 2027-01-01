/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once
#include <array>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_client.hpp>
#include <pluginlib/class_loader.hpp>
#include <wolf_msgs/msg/cartesian.hpp>
#include <wolf_msgs/msg/contact_forces.hpp>
#include <wolf_msgs/msg/controller_state.hpp>
#include <wolf_msgs/msg/mpc_observation.hpp>
#include <wolf_msgs/msg/postural.hpp>
#include <wolf_msgs/msg/wrench.hpp>
#include <wolf_msgs/srv/string.hpp>
#include <wolf_msgs/msg/loco_manipulation_observation.hpp>
#include <wolf_msgs/msg/loco_manipulation_policy.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "wolf_planner_interface/PlannerInterface.h"

namespace wolf_planner {
/** Run on a single-threaded executor: callbacks serialize observation, state and watchdog changes. */
class WolfPlannerRos {
 public:
  explicit WolfPlannerRos(rclcpp::Node::SharedPtr node);
  ~WolfPlannerRos();
  bool init();
 private:
  void observationCallback(const wolf_msgs::msg::MpcObservation& message);
  void coupledObservationCallback(const wolf_msgs::msg::LocoManipulationObservation& message);
  void controllerStateCallback(const wolf_msgs::msg::ControllerState::ConstSharedPtr& message);
  void publishReferences(const ocs2::SystemObservation& observation);
  bool referenceConsumersReady() const;
  void checkWatchdog();
  void checkControllerContract();
  void requestControlMode(const std::string& mode);
  void fault(const std::string& reason);
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<pluginlib::ClassLoader<PlannerInterface>> plannerLoader_;
  std::shared_ptr<PlannerInterface> planner_;
  rclcpp::Publisher<wolf_msgs::msg::MpcObservation>::SharedPtr observationPublisher_;
  std::array<rclcpp::Publisher<wolf_msgs::msg::Wrench>::SharedPtr, 4> forcePublishers_;
  std::array<rclcpp::Publisher<wolf_msgs::msg::Cartesian>::SharedPtr, 4> footPublishers_;
  rclcpp::Publisher<wolf_msgs::msg::Cartesian>::SharedPtr basePublisher_;
  rclcpp::Publisher<wolf_msgs::msg::Postural>::SharedPtr posturalPublisher_;
  rclcpp::Publisher<wolf_msgs::msg::ContactForces>::SharedPtr contactPublisher_;
  rclcpp::Subscription<wolf_msgs::msg::MpcObservation>::SharedPtr observationSubscription_;
  rclcpp::Subscription<wolf_msgs::msg::LocoManipulationObservation>::SharedPtr coupledObservationSubscription_;
  rclcpp::Publisher<wolf_msgs::msg::LocoManipulationPolicy>::SharedPtr coupledPolicyPublisher_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr coupledToolTarget_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr coupledToolCancel_;
  std::int64_t lastToolCommandNs_ = 0;
  std_msgs::msg::Header coupledObservationHeader_;
  ocs2::vector_t coupledMeasuredState_;
  std::uint64_t coupledEpoch_{0};
  std::uint64_t coupledSequence_{0};
  std::int64_t activatedStampNs_{0};
  bool coupledProfile_{false};
  rclcpp::Subscription<wolf_msgs::msg::ControllerState>::SharedPtr controllerStateSubscription_;
  rclcpp::Client<wolf_msgs::srv::String>::SharedPtr controlModeClient_;
  std::shared_ptr<rclcpp::AsyncParametersClient> parameterClient_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  std::vector<std::string> contactNames_;
  std::string controllerPrefix_;
  bool controllerRunning_ = false;
  bool faulted_ = false;
  bool autostart_ = false;
  bool autostartAttempted_ = false;
  bool controlModePending_ = false;
  bool policyReady_ = false;
  bool contractValidated_ = false;
  bool contractPending_ = false;
  std::size_t generation_ = 0;
  double observationTimeout_ = 0.25;
  double stateTimeout_ = 1.0;
  double startupTimeout_ = 10.0;
  double autostartDelay_ = 0.2;
  std::string currentMode_;
  std::chrono::steady_clock::time_point lastObservation_{}, lastControllerState_{};
  std::chrono::steady_clock::time_point plannerStarted_{}, controllerActivated_{}, firstPolicy_{};
  std::chrono::steady_clock::time_point lastModeRequest_{};
};
}  // namespace wolf_planner

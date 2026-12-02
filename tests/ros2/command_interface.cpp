// SPDX-License-Identifier: BSD-3-Clause
#include <wolf_planner_interface/ros2/CommandInterface.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <limits>
#include <thread>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void checkHysteresis() {
  wolf_planner::VelocityGaitPolicy policy(0.03, 0.01, 0.04, 0.02);
  require(!policy.update(0.02, 0.03), "Noise in the start deadband requested locomotion");
  require(policy.update(0.05, 0.0), "Forward command did not start locomotion");
  require(policy.update(0.02, 0.0), "Hysteresis failed to retain motion in the middle band");
  require(!policy.update(0.01, 0.02), "Stop thresholds did not select stance");
  require(policy.update(0.0, -0.05), "Negative yaw command did not start locomotion");
  policy.reset();
  require(!policy.update(0.0, -0.03), "Rearm retained the previous moving state");
  require(!policy.update(std::numeric_limits<double>::quiet_NaN(), 0.0), "Invalid command retained locomotion");
  bool rejected = false;
  try { wolf_planner::VelocityGaitPolicy invalid(0.01, 0.03, 0.04, 0.02); }
  catch (const std::invalid_argument&) { rejected = true; }
  require(rejected, "Inverted gait thresholds were accepted");
}

void run() {
  checkHysteresis();
  const auto model = std::filesystem::path(WOLF_PLANNER_SOURCE_DIR) / "wolf_planner/config/robots/spot";
  const auto ns = "/wolf_commands_" + std::to_string(Clock::now().time_since_epoch().count());
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("velocity_gait", "trot"),
    rclcpp::Parameter("idle_gait", "stance"), rclcpp::Parameter("allow_goal_commands", false),
    rclcpp::Parameter("command_timeout", 0.5)});
  auto node = std::make_shared<rclcpp::Node>("commands", ns, options);
  auto driver = std::make_shared<rclcpp::Node>("selected_controller_command", ns);
  auto publisher = driver->create_publisher<geometry_msgs::msg::Twist>("wolf_planner/twist", 1);
  auto references = std::make_shared<ocs2::ReferenceManager>();
  auto gait = std::make_shared<ocs2::legged_robot::GaitSchedule>(
      ocs2::ModeSchedule({0.5}, {15, 15}),
      ocs2::legged_robot::ModeSequenceTemplate({0.0, 1.0}, {15}), 0.1);
  wolf_planner::CommandInterface commands(node, references, gait,
      (model / "reference.info").string(), (model / "gait.info").string(),
      "wolf_planner", "world", 12, 1.0);
  ocs2::SystemObservation observation;
  observation.time = 0.0;
  observation.state = ocs2::vector_t::Zero(24);
  observation.input = ocs2::vector_t::Zero(24);
  observation.mode = 15;
  commands.reset(observation);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(driver);
  const auto tick = [&] {
    observation.time += 0.01;
    commands.setObservation(observation);
    executor.spin_some();
    commands.preSolverRun(observation.time, observation.time + 1.0, observation.state, *references);
    references->preSolverRun(observation.time, observation.time + 1.0, observation.state);
  };
  const auto wait = [&](auto predicate, const char* message, std::chrono::milliseconds timeout = 3000ms) {
    const auto deadline = Clock::now() + timeout;
    while (Clock::now() < deadline) {
      tick();
      if (predicate()) return;
      std::this_thread::sleep_for(2ms);
    }
    throw std::runtime_error(message);
  };
  wait([&] { return publisher->get_subscription_count() == 1; }, "Managed twist subscriber missing");
  require(node->count_subscribers(ns + "/wolf_planner/goal") == 0, "Managed mode exposed a goal bypass");
  require(node->count_subscribers(ns + "/wolf_planner/gait") == 0, "Managed mode exposed a manual gait bypass");
  const auto targetSpeed = [&] {
    const auto& target = references->getTargetTrajectories();
    return target.empty() ? -1.0 : target.stateTrajectory.back().head<2>().norm();
  };
  const auto request = [&](double speed) {
    geometry_msgs::msg::Twist command;
    command.linear.x = speed;
    publisher->publish(command);
  };
  const auto requestAndWait = [&](double speed, auto predicate, const char* message) {
    const auto& before = references->getTargetTrajectories();
    const double previousEpoch = before.empty() ? -1.0 : before.timeTrajectory.front();
    request(speed);
    wait([&] {
      const auto& current = references->getTargetTrajectories();
      return !current.empty() && current.timeTrajectory.front() > previousEpoch && predicate();
    }, message, 250ms);  // An explicit stop must arrive before the 500 ms watchdog.
  };
  const auto movingSoon = [&] {
    const auto schedule = gait->getModeSchedule(observation.time, observation.time + 2.0);
    return schedule.modeAtTime(observation.time + 1.2) != 15 ||
           schedule.modeAtTime(observation.time + 1.6) != 15;
  };

  requestAndWait(0.005, [&] { return targetSpeed() == 0.0; }, "Deadband command did not produce zero target");
  require(!movingSoon(), "Deadband command requested stepping");
  requestAndWait(0.06, [&] { return std::abs(targetSpeed() - 0.06) < 1e-10; }, "Native twist did not reach target trajectory");
  require(movingSoon(), "Native twist did not schedule the configured walking gait");
  requestAndWait(0.02, [&] { return std::abs(targetSpeed() - 0.02) < 1e-10; }, "Middle-band command lost moving hysteresis");
  require(movingSoon(), "Middle-band command canceled the walking gait");
  requestAndWait(0.0, [&] { return targetSpeed() == 0.0; }, "Explicit stop did not zero the target");
  require(!movingSoon(), "Explicit stop did not schedule stance");
  requestAndWait(0.06, [&] { return targetSpeed() > 0.05; }, "Fresh motion command did not restart");
  wait([&] { return targetSpeed() == 0.0; }, "Expired command retained a moving target");
  require(!movingSoon(), "Command timeout did not schedule stance");
  commands.disable();
  request(0.1);
  const auto disabledUntil = Clock::now() + 50ms;
  while (Clock::now() < disabledUntil) { tick(); std::this_thread::sleep_for(2ms); }
  require(targetSpeed() == 0.0, "Disabled command transport accepted motion");
  observation.time = 0.0;
  references->setTargetTrajectories(ocs2::TargetTrajectories({0.0}, {observation.state}, {observation.input}));
  references->preSolverRun(0.0, 1.0, observation.state);  // The actual PlannerInterface resets its MPC reference before reset().
  commands.reset(observation);
  requestAndWait(0.02, [&] { return targetSpeed() == 0.0; }, "Rearm replayed a moving command");
  require(!movingSoon(), "Rearm did not start from stance");
  requestAndWait(0.06, [&] { return targetSpeed() > 0.05; }, "Rearmed transport rejected a fresh command");
  require(movingSoon(), "Rearmed transport did not schedule fresh locomotion");
  std::cout << "NATIVE_COMMAND_GAIT PASS: actual ROS twist delivery, hysteresis, gait scheduling, zero/timeout stance, disable and rearm\n";
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try { run(); }
  catch (const std::exception& error) { std::cerr << "NATIVE_COMMAND_GAIT FAIL: " << error.what() << '\n'; result = 1; }
  rclcpp::shutdown();
  return result;
}

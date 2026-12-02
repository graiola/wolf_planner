/* SPDX-License-Identifier: BSD-3-Clause */
#include <pinocchio/fwd.hpp>
#include "wolf_planner/WolfPlannerRos.h"
#include <ocs2_core/misc/LoadData.h>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <regex>
#include <sstream>
#include <thread>

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using wolf_msgs::msg::Cartesian;
using wolf_msgs::msg::ContactForces;
using wolf_msgs::msg::ControllerState;
using wolf_msgs::msg::MpcObservation;
using wolf_msgs::msg::Postural;
using wolf_msgs::msg::Wrench;
using ModeService = wolf_msgs::srv::String;

void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}
double age(Clock::time_point time) {
  return std::chrono::duration<double>(Clock::now() - time).count();
}
std::vector<std::string> jointNames() {
  std::vector<std::string> result;
  for (const auto* leg : {"lf", "lh", "rf", "rh"})
    for (const auto* joint : {"haa", "hfe", "kfe"}) result.push_back(std::string(leg) + "_" + joint + "_joint");
  return result;
}
const std::vector<std::string> kContacts{"lf_foot", "lh_foot", "rf_foot", "rh_foot"};

/** Synthetic transport peer only. It does not emulate WBID or robot dynamics. */
class SyntheticController final : public rclcpp::Node {
 public:
  SyntheticController(const std::string& testNamespace, const std::filesystem::path& task)
      : Node("wolf_controller", testNamespace) {
    declare_parameter("mpc_contract_version", 2);
    declare_parameter("mpc_world_frame", "world");
    declare_parameter("mpc_joint_names", jointNames());
    declare_parameter("mpc_contact_names", kContacts);
    ocs2::vector_t initial = ocs2::vector_t::Zero(24);
    ocs2::loadData::loadEigenMatrix(task.string(), "initialState", initial);
    state.assign(initial.data(), initial.data() + initial.size());
    observationPublisher_ = create_publisher<MpcObservation>("wolf_controller/mpc_observation", 4);
    statePublisher_ = create_publisher<ControllerState>("wolf_controller/controller_state", 4);
    modeService_ = create_service<ModeService>("wolf_controller/set_control_mode",
      [this](const std::shared_ptr<ModeService::Request> request, std::shared_ptr<ModeService::Response> response) {
        if (request->data == "MPC") {
          ++mpcRequests;
          response->success = receipts.size() == 11 && std::all_of(receipts.begin(), receipts.end(),
            [](const auto& item) { return age(item.second) < 0.5; });
          if (response->success && admissionOnlyRequests > 0) {
            --admissionOnlyRequests;  // Accepted into a queue, then rejected before a control tick.
          } else if (response->success) {
            mode = "EXT";
          }
        } else {
          response->success = request->data == "WPG";
          if (response->success) { ++wpgRequests; mode = "WPG"; }
        }
      });
    for (const auto& foot : kContacts) {
      footSubscriptions_.push_back(create_subscription<Cartesian>("wolf_controller/reference/" + foot, 1,
        [this, foot](Cartesian::ConstSharedPtr message) { checkCartesian(*message, foot); }));
      forceSubscriptions_.push_back(create_subscription<Wrench>("wolf_controller/reference/" + foot + "_wrench", 1,
        [this, foot](Wrench::ConstSharedPtr message) {
          checkHeader(message->header, foot + "_wrench");
          require(std::isfinite(message->wrench.force.x) && std::isfinite(message->wrench.force.y) &&
              std::isfinite(message->wrench.force.z), "Nonfinite force");
        }));
    }
    baseSubscription_ = create_subscription<Cartesian>("wolf_controller/reference/waist", 1,
      [this](Cartesian::ConstSharedPtr message) { checkCartesian(*message, "waist"); });
    posturalSubscription_ = create_subscription<Postural>("wolf_controller/reference/postural", 1,
      [this](Postural::ConstSharedPtr message) {
        checkHeader(message->header, "postural");
        ++referenceCount;
        require(message->name == jointNames() && message->positions.size() == 12 && message->velocities.size() == 12,
                "Incorrect postural names, offset, or accumulating vector size");
        for (double value : message->positions) require(std::isfinite(value), "Nonfinite joint position");
        for (double value : message->velocities) require(std::isfinite(value), "Nonfinite joint velocity");
      });
    contactSubscription_ = create_subscription<ContactForces>("wolf_controller/reference/contacts", 1,
      [this](ContactForces::ConstSharedPtr message) {
        checkHeader(message->header, "contacts");
        require(message->name == kContacts && message->des_contact.size() == 4, "Incorrect named contact mapping");
      });
    normalizedSubscription_ = create_subscription<MpcObservation>("wolf_planner/mpc_observation", 1,
      [this](MpcObservation::ConstSharedPtr message) {
        ++normalizedCount;
        require(message->time >= 0.0 && message->time < 10.0, "Observation epoch was not normalized");
      });
    timer_ = create_wall_timer(20ms, [this] { publish(); });
  }

  void removeFootConsumer() { footSubscriptions_.front().reset(); }
  std::string mode = "WPG";
  bool active = true;
  bool malformed = false;
  std::size_t admissionOnlyRequests = 1;
  std::size_t referenceCount = 0, normalizedCount = 0, mpcRequests = 0, wpgRequests = 0;
  std::map<std::string, Clock::time_point> receipts;

 private:
  void publish() {
    MpcObservation observation;
    observation.time = 100.0 + age(start_);
    observation.mode = 15;
    observation.state.value = state;
    observation.input.value.assign(malformed ? 48 : 24, 0.0F);
    observationPublisher_->publish(observation);
    ControllerState controllerState;
    controllerState.header.stamp = now();
    controllerState.current_state = active ? "ACTIVE" : "IDLE";
    controllerState.current_mode = mode;
    statePublisher_->publish(controllerState);
  }
  void checkHeader(const std_msgs::msg::Header& header, const std::string& topic) {
    receipts[topic] = Clock::now();
    require(header.frame_id == "world" && header.stamp.sec > 0, "Bad reference header on " + topic);
  }
  void checkCartesian(const Cartesian& message, const std::string& topic) {
    checkHeader(message.header, topic);
    const auto& q = message.pose.orientation;
    require(std::abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) < 1e-6, "Invalid quaternion on " + topic);
    for (double value : {message.pose.position.x, message.pose.position.y, message.pose.position.z,
                        message.twist.linear.x, message.twist.linear.y, message.twist.linear.z,
                        message.twist.angular.x, message.twist.angular.y, message.twist.angular.z})
      require(std::isfinite(value), "Nonfinite Cartesian reference on " + topic);
  }
  Clock::time_point start_ = Clock::now();
  std::vector<float> state;
  rclcpp::Publisher<MpcObservation>::SharedPtr observationPublisher_;
  rclcpp::Publisher<ControllerState>::SharedPtr statePublisher_;
  rclcpp::Service<ModeService>::SharedPtr modeService_;
  std::vector<rclcpp::Subscription<Cartesian>::SharedPtr> footSubscriptions_;
  std::vector<rclcpp::Subscription<Wrench>::SharedPtr> forceSubscriptions_;
  rclcpp::Subscription<Cartesian>::SharedPtr baseSubscription_;
  rclcpp::Subscription<Postural>::SharedPtr posturalSubscription_;
  rclcpp::Subscription<ContactForces>::SharedPtr contactSubscription_;
  rclcpp::Subscription<MpcObservation>::SharedPtr normalizedSubscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

template <typename Predicate>
void spinUntil(rclcpp::executors::SingleThreadedExecutor& executor, Predicate predicate,
               double timeout, const std::string& description) {
  const auto started = Clock::now();
  while (rclcpp::ok() && age(started) < timeout) {
    executor.spin_some();
    if (predicate()) return;
    std::this_thread::sleep_for(2ms);
  }
  throw std::runtime_error("Timed out: " + description);
}

void run(const std::string& plannerType) {
  require(plannerType == "default" || plannerType == "adaptive", "Expected default or adaptive planner type");
  const std::filesystem::path model = std::filesystem::path(WOLF_PLANNER_SOURCE_DIR) / "wolf_planner/config/robots/spot";
  const std::filesystem::path testDir = WOLF_PLANNER_TEST_DIR;
  std::ifstream source(model / "task.info");
  require(source.good(), "Spot task file not found");
  std::string task((std::istreambuf_iterator<char>(source)), std::istreambuf_iterator<char>());
  task = std::regex_replace(task, std::regex("modelFolderCppAd\\s+[^\\n]+"),
                            "modelFolderCppAd " + (testDir / "codegen/spot").string());
  task = std::regex_replace(task, std::regex("(printSolverStatistics\\s+)true"), "$1false");
  task = std::regex_replace(task, std::regex("(verboseCppAd\\s+)true"), "$1false");
  const auto taskFile = testDir / "spot_task.info";
  std::ofstream(taskFile) << task;
  const auto testNamespace = "/wolf_planner_native_validation_" + std::to_string(Clock::now().time_since_epoch().count());
  auto controller = std::make_shared<SyntheticController>(testNamespace, taskFile);
  controller->active = false;
  constexpr double startupTimeout = 2.0;
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("task_file", taskFile.string()),
    rclcpp::Parameter("codegen_cache_directory", (testDir / "codegen").string()),
    rclcpp::Parameter("urdf_file", (model / "spot.urdf").string()),
    rclcpp::Parameter("reference_file", (model / "reference.info").string()),
    rclcpp::Parameter("gait_file", (model / "gait.info").string()),
    rclcpp::Parameter("planner_type", plannerType),
    rclcpp::Parameter("autostart", true), rclcpp::Parameter("visualize", false),
    rclcpp::Parameter("allow_goal_commands", false),
    rclcpp::Parameter("startup_timeout", startupTimeout), rclcpp::Parameter("observation_timeout", 0.5)});
  auto node = std::make_shared<rclcpp::Node>("wolf_planner", testNamespace, options);
  wolf_planner::WolfPlannerRos planner(node);
  require(planner.init(), "Planner initialization failed");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller);
  executor.add_node(node);
  const auto idleStart = Clock::now();
  spinUntil(executor, [&] { return age(idleStart) > startupTimeout + 0.25; },
            startupTimeout + 1.0, "operator wait before ACTIVE posture");
  require(controller->referenceCount == 0 && controller->mpcRequests == 0 && controller->wpgRequests == 0,
          "Autostart acted or faulted before the operator reached ACTIVE posture");
  controller->active = true;
  spinUntil(executor, [&] { return controller->mode == "EXT" && controller->referenceCount >= 25; },
            25.0, "initial valid policy and guarded activation");
  require(controller->normalizedCount > 0, "Normalized observation publisher missing");
  require(controller->mpcRequests >= 2,
          "Planner treated admitted request as applied mode and failed to retry");
  require(node->count_subscribers(testNamespace + "/wolf_planner/goal") == 0,
          "Managed planner exposed a pose-goal input that bypasses controller arbitration");
  std::cout << "PASS operator wait beyond startup timeout, valid policy, guarded activation, all eleven named reference channels, finite vectors and unit quaternions\n";

  auto previousRequests = controller->wpgRequests;
  controller->malformed = true;
  spinUntil(executor, [&] { return controller->wpgRequests > previousRequests; }, 5.0, "malformed observation rejection");
  const auto stoppedCount = controller->referenceCount;
  spinUntil(executor, [&] { return age(controller->receipts.at("postural")) > 0.3; }, 3.0, "stopped reference stream");
  require(controller->referenceCount <= stoppedCount + 1, "References continued after malformed observation");
  std::cout << "PASS malformed 48-input observation stops references and requests WPG\n";

  controller->active = false;
  const auto inactiveStart = Clock::now();
  spinUntil(executor, [&] { return age(inactiveStart) > 0.3; }, 1.0, "inactive transition");
  controller->malformed = false;
  controller->active = true;
  const auto previousCount = controller->referenceCount;
  spinUntil(executor, [&] { return controller->mode == "EXT" && controller->referenceCount >= previousCount + 15; },
            25.0, "rearm after inactive transition");
  std::cout << "PASS inactive transition permits clean MPC rearm\n";

  previousRequests = controller->wpgRequests;
  controller->removeFootConsumer();
  spinUntil(executor, [&] { return controller->wpgRequests > previousRequests; }, 8.0, "missing reference consumer fault");
  std::cout << "PASS lost reference consumer stops MPC\n";
  std::cout << "NATIVE_ROS2_SMOKE PASS plugin=" << plannerType << " references=" << controller->referenceCount
            << " MPC_requests=" << controller->mpcRequests << " WPG_requests=" << controller->wpgRequests << '\n';
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int status = 0;
  try { run(argc > 1 ? argv[1] : "default"); }
  catch (const std::exception& error) { std::cerr << "NATIVE_ROS2_SMOKE FAIL: " << error.what() << '\n'; status = 1; }
  rclcpp::shutdown();
  return status;
}

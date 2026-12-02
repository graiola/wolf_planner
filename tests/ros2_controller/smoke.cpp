/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef WOLF_GATE_CONTROLLER_ONLY
#include <pinocchio/fwd.hpp>
#include <wolf_planner/WolfPlannerRos.h>
#endif
#include <wolf_controller/controller_wrapper.h>
#include <wolf_controller_utils/ros2_param_getter.h>
#include <wolf_wbid/wbid/qp/qp_solver_factory.h>
#include <wolf_msgs/msg/cartesian.hpp>
#include <wolf_msgs/msg/postural.hpp>
#include <wolf_msgs/msg/postural_task.hpp>
#include <wolf_msgs/msg/wrench.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <map>
#include <memory>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using Core = wolf_controller::ControllerCore;
using StateMachine = wolf_controller::StateMachine;
using ModeService = wolf_msgs::srv::String;
using Cartesian = wolf_msgs::msg::Cartesian;
using Wrench = wolf_msgs::msg::Wrench;
using Contacts = wolf_msgs::msg::ContactForces;
using Postural = wolf_msgs::msg::Postural;
constexpr double kPeriod = 0.005;

void require(bool condition, const std::string& description) {
  if (!condition) throw std::runtime_error(description);
}
double age(Clock::time_point start) {
  return std::chrono::duration<double>(Clock::now() - start).count();
}
std::string readFile(const std::filesystem::path& path) {
  std::ifstream file(path);
  require(file.good(), "Cannot read " + path.string());
  return std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
}

struct ModelFiles {
  std::filesystem::path config = std::filesystem::path(WOLF_PLANNER_SOURCE_DIR) / "wolf_planner/config/robots/spot";
  std::filesystem::path controllerUrdf;
  std::filesystem::path srdf = std::filesystem::path(WOLF_CONTROLLER_FIXTURE_DIR) / "spot.srdf";
  std::filesystem::path controllerParameters;

  std::filesystem::path plannerUrdf() const { return config / (config.filename().string() + ".urdf"); }
};

ModelFiles modelFiles(int argc, char** argv, int firstArgument) {
  ModelFiles result;
  bool customModel = false, customSrdf = false;
  for (int i = firstArgument; i < argc; i += 2) {
    require(i + 1 < argc, "A model option is missing its path value");
    const std::string option = argv[i];
    if (option == "--robot-config") { result.config = std::filesystem::canonical(argv[i + 1]); customModel = true; }
    else if (option == "--controller-urdf") result.controllerUrdf = std::filesystem::canonical(argv[i + 1]);
    else if (option == "--srdf") { result.srdf = std::filesystem::canonical(argv[i + 1]); customSrdf = true; }
    else if (option == "--controller-params") result.controllerParameters = std::filesystem::canonical(argv[i + 1]);
    else throw std::invalid_argument("Unknown model option: " + option);
  }
  require(firstArgument == argc || (customModel && customSrdf && !result.controllerUrdf.empty() &&
                                   !result.controllerParameters.empty()),
          "All four custom model options are required: robot-config, controller-urdf, srdf and controller-params");
  if (result.controllerUrdf.empty()) result.controllerUrdf = result.plannerUrdf();
  return result;
}

struct SolverAudit {
  std::size_t wpgBounds = 0, extStanceBounds = 0, extSwingBounds = 0, successfulSolves = 0;
};

/** Inspect the assembled QP, then forward it unchanged to the real solver. */
class AuditingSolver final : public wolf_wbid::IQPSolver {
 public:
  AuditingSolver(Core& core, SolverAudit& audit)
      : core_(core), audit_(audit), delegate_(wolf_wbid::CreateSolverByName("qpOASES")) {
    require(delegate_ != nullptr, "Real qpOASES solver is unavailable");
  }
  std::string name() const override { return delegate_->name(); }
  void setEpsRegularisation(double eps) override { delegate_->setEpsRegularisation(eps); }
  wolf_wbid::QPSolution solve(const wolf_wbid::QPProblem& qp) override {
    const auto& model = *core_.getRobotModel();
    const auto& feet = model.getFootNames();
    const int joints = model.getJointNum();
    require(qp.n() == joints + 3 * static_cast<int>(feet.size()) &&
            qp.l.size() == qp.n() && qp.u.size() == qp.n(), "Unexpected assembled WBID variable layout");
    const bool external = core_.getControlMode() == Core::EXT;
    for (std::size_t i = 0; i < feet.size(); ++i) {
      const auto lower = qp.l.segment<3>(joints + 3 * i);
      const auto upper = qp.u.segment<3>(joints + 3 * i);
      if (!core_.getIDProblem()->isContactEnabled(feet[i])) {
        require(lower.isZero(0.0) && upper.isZero(0.0),
                "Released contact missing exact zero-force bounds in assembled QP: " + feet[i]);
        if (external) ++audit_.extSwingBounds;
      } else if (external) {
        require((lower.array() == -1e20).all() && (upper.array() == 1e20).all(),
                "EXT stance unexpectedly inherited WPG force minima/caps: " + feet[i]);
        ++audit_.extStanceBounds;
      } else {
        const Eigen::Vector3d expected(-2000.0, -2000.0, 0.1 * 9.81 * model.getMass() / 4.0);
        require((lower - expected).norm() < 1e-10 && (upper.array() == 2000.0).all(),
                "WPG stance force bounds changed: " + feet[i]);
        ++audit_.wpgBounds;
      }
    }
    auto result = delegate_->solve(qp);
    if (result.success) ++audit_.successfulSolves;
    return result;
  }
 private:
  Core& core_;
  SolverAudit& audit_;
  std::unique_ptr<wolf_wbid::IQPSolver> delegate_;
};

// Custom models load their actual controller YAML. Only measured-state input,
// reflexes, sensor filters, reference timeout and the real QP backend are fixture
// overrides. The default Spot fixture retains its recorded finite gains.
rclcpp::NodeOptions controllerOptions(const std::filesystem::path& parameterFile) {
  std::vector<rclcpp::Parameter> parameters{
    {"estimation_position_type", "ground_truth"}, {"estimation_orientation_type", "ground_truth"},
    {"activate_step_reflex", false}, {"activate_push_recovery", false},
    {"default_cutoff_freq_qdot", 30.0}, {"default_cutoff_freq_gyroscope", 30.0},
    {"default_cutoff_freq_accelerometer", 30.0},
    {"mpc_contact_reference_timeout", 0.5}, {"qp_solver", "qpOASES"}
  };
  rclcpp::NodeOptions result;
  result.automatically_declare_parameters_from_overrides(true);
  if (!parameterFile.empty()) {
    result.arguments({"--ros-args", "--params-file", parameterFile.string()});
    result.parameter_overrides(parameters);
    return result;
  }
  parameters.insert(parameters.end(), {
    {"default_duty_factor", 0.3}, {"default_swing_frequency", 4.5},
    {"default_contact_threshold", 25.0}, {"default_step_height", 0.2},
    {"max_step_height", 0.3}, {"max_step_length", 0.7}, {"max_base_height", 0.55},
    {"max_base_roll", 0.523}, {"min_base_roll", -0.523},
    {"max_base_pitch", 0.523}, {"min_base_pitch", -0.523},
    {"default_base_linear_velocity", 0.0}, {"default_base_angular_velocity", 0.0},
    {"min_forces_weight", 0.0}, {"min_qddot_weight", 0.0},
    {"gains.Kp_leg.haa", 100.0}, {"gains.Kp_leg.hfe", 100.0}, {"gains.Kp_leg.kfe", 1.0},
    {"gains.Kd_leg.haa", 1.0}, {"gains.Kd_leg.hfe", 1.0}, {"gains.Kd_leg.kfe", 0.1},
    {"gains.waist.weight", 50.0}, {"gains.com.weight", 100.0},
    {"gains.angular_momentum.weight", 0.01}, {"gains.angular_momentum.lambda1", 0.0},
    {"gains.angular_momentum.K.roll", 1.0}, {"gains.angular_momentum.K.pitch", 1.0},
    {"gains.angular_momentum.K.yaw", 1.0},
    {"gains.postural.lambda1", 1.0}, {"gains.postural.lambda2", 1.0}, {"gains.postural.weight", 1.0},
    {"gains.com.lambda1", 1.0}, {"gains.com.lambda2", 1.0},
    {"gains.waist.lambda1", 1.0}, {"gains.waist.lambda2", 1.0}, {"gains.waist.type", ""}
  });
  const std::vector<std::string> axes{"x", "y", "z", "roll", "pitch", "yaw"};
  for (const auto& foot : std::vector<std::string>{"lf_foot", "lh_foot", "rf_foot", "rh_foot"}) {
    parameters.emplace_back("gains." + foot + ".weight", 100.0);
    parameters.emplace_back("gains." + foot + "_wrench.weight", 2.0);
    parameters.emplace_back("gains." + foot + ".lambda1", 0.0);
    parameters.emplace_back("gains." + foot + ".lambda2", 0.0);
    parameters.emplace_back("gains." + foot + ".type", "");
    parameters.emplace_back("gains." + foot + "_wrench.lambda1", 0.0);
    for (std::size_t i = 0; i < axes.size(); ++i) {
      parameters.emplace_back("gains." + foot + ".Kp." + axes[i], i < 3 ? 1000.0 : 0.0);
      parameters.emplace_back("gains." + foot + ".Kd." + axes[i], i < 3 ? 63.0 : 0.0);
    }
  }
  const std::array<double, 6> waistKp{0, 0, 0, 240, 140, 80};
  const std::array<double, 6> waistKd{0, 0, 0, 31, 23, 18};
  for (std::size_t i = 0; i < axes.size(); ++i) {
    parameters.emplace_back("gains.waist.Kp." + axes[i], waistKp[i]);
    parameters.emplace_back("gains.waist.Kd." + axes[i], waistKd[i]);
    if (i < 3) {
      parameters.emplace_back("gains.com.Kp." + axes[i], 100.0);
      parameters.emplace_back("gains.com.Kd." + axes[i], 20.0);
    }
  }
  result.parameter_overrides(parameters);
  return result;
}

/** Production controller and WBID; only the measured-state source is a fixture. */
class ControllerFixture {
 public:
  ControllerFixture(const std::string& testNamespace, const ModelFiles& files)
      : node(std::make_shared<rclcpp_lifecycle::LifecycleNode>("wolf_controller", testNamespace, controllerOptions(files.controllerParameters))),
        scope(node), core(std::make_unique<Core>()) {
    if (!files.controllerParameters.empty()) {
      require(node->has_parameter("gains.com.Kp.x") && node->has_parameter("gains.waist.weight") &&
              node->has_parameter("default_contact_threshold"),
              "Custom controller YAML did not match this namespaced controller node");
      std::cout << "CONTROLLER_PARAMETERS com_kp_x=" << node->get_parameter("gains.com.Kp.x").as_double()
                << " waist_weight=" << node->get_parameter("gains.waist.weight").as_double() << '\n';
    }
    require(core->init(kPeriod, readFile(files.controllerUrdf), readFile(files.srdf),
                      testNamespace), "ControllerCore initialization failed");
    feet = wolf_controller::mpc_contract::canonicalLegOrder(core->getRobotModel()->getFootNames());
    require(feet.size() == 4, "Controller model does not expose four named feet");
    core->setImu(Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, 9.81));
    core->getIDProblem()->init(testNamespace, kPeriod);
    wrapper = std::make_unique<ControllerRosWrapper>(node, core.get());
    core->getIDProblem()->setSolver(std::make_unique<AuditingSolver>(*core, solverAudit));
    node->configure();
    node->activate();
    require(node->get_current_state().label() == "active", "Lifecycle publishers not activated");
    wrapper->setActive(true);
    down = core->getRobotModel()->getStandDownJointPostion();
    up = core->getRobotModel()->getStandUpJointPostion();
    require(up.size() == 18 && down.size() == 18, "Expected twelve actuated joints and six floating-base coordinates");
    std::cout << "CONTROLLER_MODEL mass_kg=" << core->getRobotModel()->getMass()
              << " name=" << core->getRobotModel()->getRobotModelName() << '\n';
    sample(down, core->getRobotModel()->getStandDownHeight());
    tick(false);
  }

  void sample(const Eigen::VectorXd& joints, double height) {
    require(joints.size() == 18 && joints.allFinite(), "Measured fixture posture dimensions/values");
    // Match the ros2_control plugin's generalized-index setters. The first six
    // model coordinates are supplied separately by the external state estimate.
    for (unsigned i = 6; i < 18; ++i) {
      core->setJointPosition(i, joints(i));
      core->setJointVelocity(i, 0.0);
      core->setJointAcceleration(i, 0.0);
      core->setJointEffort(i, 0.0);
    }
    sampledJoints = joints.tail(12);
    core->setImu(Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, 9.81));
    core->setExtEstimatedState(Eigen::Vector3d(0, 0, height), Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
    for (const auto& foot : feet) {
      const Eigen::Vector3d worldForce(0, 0, core->getRobotModel()->getMass() * 9.81 / 4.0);
      const Eigen::Vector3d localForce = core->getRobotModel()->getFootPoseInWorld(foot).linear().transpose() * worldForce;
      core->setExtEstimatedContactState(foot, true, localForce);
    }
  }

  void tick(bool publish = true) {
    wrapper->updateExternalReferences();
    watchdogAnomaly = watchdogAnomaly || core->getStateMachine()->getCurrentState() == StateMachine::ANOMALY;
    core->update(kPeriod);
    ++ticks;
    Eigen::VectorXd measured;
    require(core->getRobotModel()->getJointPosition(measured) && measured.size() == 18 && measured.allFinite(),
            "Model measured generalized positions invalid");
    require((measured.tail(12) - sampledJoints).norm() < 1e-10,
            "Actual model joint positions do not match the measured fixture posture");
    require(core->getDesiredJointEfforts().size() == 18 && core->getDesiredJointEfforts().allFinite(),
            "Controller produced nonfinite or incorrectly sized joint torques");
    if (core->getStateMachine()->getCurrentState() == StateMachine::ACTIVE) ++activeTicks;
    if (publish) wrapper->publish(node->now(), rclcpp::Duration::from_seconds(kPeriod));
  }

  void standUp() {
    require(core->getStateMachine()->getCurrentState() == StateMachine::IDLE,
            "Real stand-up did not start from IDLE");
    core->standUp(true);
    double standingTime = 0.0;
    bool sawInit = false, sawStanding = false;
    for (std::size_t i = 0; i < 4000; ++i) {
      const auto state = core->getStateMachine()->getCurrentState();
      sawInit |= state == StateMachine::INIT;
      sawStanding |= state == StateMachine::STANDING_UP;
      if (state == StateMachine::STANDING_UP) standingTime += kPeriod;
      const double blend = std::min(1.0, standingTime / 5.0);
      const Eigen::VectorXd measured = (1.0 - blend) * down + blend * up;
      const double height = (1.0 - blend) * core->getRobotModel()->getStandDownHeight() +
                            blend * core->getRobotModel()->getStandUpHeight();
      sample(measured, height);
      tick(false);
      require(core->getStateMachine()->getCurrentState() != StateMachine::ANOMALY,
              "Real controller entered ANOMALY during stand-up");
      if (core->getStateMachine()->getCurrentState() == StateMachine::ACTIVE) {
        require(sawInit && sawStanding, "Stand-up skipped the real INIT/STANDING_UP states");
        sample(up, core->getRobotModel()->getStandUpHeight());
        tick(false);
        require(core->getStateMachine()->getCurrentState() == StateMachine::ACTIVE,
                "First ACTIVE WBID solve failed");
        std::cout << "PASS real IDLE -> INIT -> STANDING_UP -> ACTIVE, finite WBID torques; ticks=" << ticks << std::endl;
        return;
      }
    }
    throw std::runtime_error("Stand-up did not reach ACTIVE within 20 seconds of controller time");
  }

  void checkBulkJointState() {
    Eigen::VectorXd initial;
    require(core->getRobotModel()->getJointPosition(initial), "Cannot read pre-setter baseline");
    const Eigen::VectorXd positions = up.tail(12);
    const Eigen::VectorXd zeros = Eigen::VectorXd::Zero(12);
    core->setJointState(positions, zeros, zeros, zeros);
    sampledJoints = positions;
    tick(false);
    Eigen::VectorXd before;
    require(core->getRobotModel()->getJointPosition(before), "Cannot read bulk-setter baseline");
    require((before.head(6) - initial.head(6)).norm() < 1e-10,
            "Valid actuated joint update changed the observed floating-base pose");
    const Eigen::VectorXd changed = positions.array() + 0.1;
    const auto rejected = [&](const Eigen::VectorXd& p, const Eigen::VectorXd& v,
                              const Eigen::VectorXd& a, const Eigen::VectorXd& t) {
      bool threw = false;
      try { core->setJointState(p, v, a, t); }
      catch (const std::invalid_argument&) { threw = true; }
      require(threw, "Bulk joint setter accepted generalized or mismatched vector dimensions");
    };
    const Eigen::VectorXd generalized = Eigen::VectorXd::Constant(18, 0.1);
    rejected(generalized, generalized, generalized, generalized);
    rejected(changed, Eigen::VectorXd::Zero(11), zeros, zeros);
    rejected(changed, zeros, Eigen::VectorXd::Zero(11), zeros);
    rejected(changed, zeros, zeros, Eigen::VectorXd::Zero(11));
    // All invalid calls happen before this update. A partial position write in
    // any rejected request would change the model and fail the measured check.
    tick(false);
    Eigen::VectorXd after, velocity, effort;
    require(core->getRobotModel()->getJointPosition(after) &&
            core->getRobotModel()->getJointVelocity(velocity) &&
            core->getRobotModel()->getJointEffort(effort), "Cannot read bulk-setter result");
    require((before - after).norm() < 1e-10 && velocity.tail(12).norm() < 1e-10 &&
            effort.tail(12).norm() < 1e-10, "Rejected bulk joint state changed measured state");
    sample(down, core->getRobotModel()->getStandDownHeight());
    tick(false);
    std::cout << "PASS actuated-only bulk setter accepts 12 joints, rejects 18/mismatches before mutation" << std::endl;
  }

  void reportSolverAudit() const {
    require(solverAudit.wpgBounds > 0 && solverAudit.extStanceBounds > 0 &&
            solverAudit.extSwingBounds > 0 && solverAudit.successfulSolves > 0,
            "Did not exercise WPG, EXT stance, EXT swing and real qpOASES solves");
    std::cout << "PASS assembled QP retains WPG bounds and unbounded EXT stance, zeroes EXT swing; real solves="
              << solverAudit.successfulSolves << std::endl;
  }

  SolverAudit solverAudit;
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node;
  wolf_controller_utils::ScopedLocalControllerParamNode scope;
  std::unique_ptr<Core> core;
  std::unique_ptr<ControllerRosWrapper> wrapper;
  std::vector<std::string> feet;
  Eigen::VectorXd down, up, sampledJoints;
  std::size_t ticks = 0, activeTicks = 0;
  bool watchdogAnomaly = false;
};

class Observer : public rclcpp::Node {
 public:
  struct TimedPostural {
    Postural message;
    Clock::time_point received;
  };
  struct TimedPosturalTelemetry {
    wolf_msgs::msg::PosturalTask message;
    Clock::time_point received;
    unsigned contactMode;
  };

  Observer(const std::string& testNamespace, Core& controller)
      : Node("integration_observer", testNamespace), core_(&controller),
        feet_(wolf_controller::mpc_contract::canonicalLegOrder(controller.getRobotModel()->getFootNames())) {
    mode = create_client<ModeService>("wolf_controller/set_control_mode");
    observation = create_subscription<wolf_msgs::msg::MpcObservation>("wolf_controller/mpc_observation", 1,
      [this](wolf_msgs::msg::MpcObservation::ConstSharedPtr msg) {
        require(msg->state.value.size() == 24 && msg->input.value.size() == 24, "Real controller observation dimensions");
        for (float v : msg->state.value) require(std::isfinite(v), "Nonfinite measured state");
        for (float v : msg->input.value) require(std::isfinite(v), "Nonfinite measured input");
        require(std::isfinite(msg->time) && (observations == 0 || msg->time > lastObservationTime),
                "Controller observation time is nonfinite or did not advance");
        lastObservationTime = msg->time;
        ++observations;
      });
    for (const auto& name : feet_) {
      cartesian.push_back(create_subscription<Cartesian>("wolf_controller/reference/" + name, 1,
        [this, name](Cartesian::ConstSharedPtr msg) { recordPose(name, *msg); ++references; }));
      wrenches.push_back(create_subscription<Wrench>("wolf_controller/reference/" + name + "_wrench", 1,
        [this, name](Wrench::ConstSharedPtr msg) {
          require(msg->header.frame_id == "world", "Planner wrench frame");
          forces[name] = *msg;
          remember(forceHistory[name], *msg);
        }));
    }
    cartesian.push_back(create_subscription<Cartesian>("wolf_controller/reference/waist", 1,
      [this](Cartesian::ConstSharedPtr msg) { recordPose("waist", *msg); }));
    contacts = create_subscription<Contacts>("wolf_controller/reference/contacts", 1,
      [this](Contacts::ConstSharedPtr msg) {
        require(msg->name.size() == 4 && msg->des_contact.size() == 4 &&
                std::set<std::string>(msg->name.begin(), msg->name.end()) == std::set<std::string>(feet_.begin(), feet_.end()),
                "Reference contact names/dimensions");
        planned = *msg;
        lastContactReceipt = Clock::now();
        unsigned mode = 0;
        const std::array<unsigned, 4> bits{8, 2, 4, 1};
        for (std::size_t i = 0; i < bits.size(); ++i) {
          const auto j = std::find(feet_.begin(), feet_.end(), msg->name[i]) - feet_.begin();
          if (msg->des_contact[i]) mode |= bits[j];
        }
        publishedModes.insert(mode);
      });
    postural = create_subscription<Postural>("wolf_controller/reference/postural", 1,
      [this](Postural::ConstSharedPtr msg) {
        require(msg->name.size() == 12 && msg->positions.size() == 12 && msg->velocities.size() == 12 &&
                std::set<std::string>(msg->name.begin(), msg->name.end()).size() == 12,
                "Postural reference names/dimensions");
        posture = *msg;
        remember(postureHistory, TimedPostural{*msg, Clock::now()});
        matchPosturalReferences();
      });
    actualPostural = create_subscription<wolf_msgs::msg::PosturalTask>("wolf_controller/postural", 1,
      [this](wolf_msgs::msg::PosturalTask::ConstSharedPtr msg) {
        if (core_->getControlMode() != Core::EXT) return;
        remember(actualPostureHistory, TimedPosturalTelemetry{*msg, Clock::now(), actualContactMode()});
        matchPosturalReferences();
      });
  }

  void matchPosturalReferences() {
    if (core_->getControlMode() != Core::EXT) return;
    // The executor may deliver task telemetry before its corresponding input
    // reference. Correlate in both callback orders using bounded histories;
    // receiving a late match never refreshes either message's original age.
    for (auto actual = actualPostureHistory.begin(); actual != actualPostureHistory.end();) {
      bool matched = false;
      const auto& msg = actual->message;
      for (const auto& recorded : postureHistory) {
        const auto& reference = recorded.message;
        matched = reference.name.size() == 12;
        bool changed = false;
        for (std::size_t i = 0; matched && i < reference.name.size(); ++i) {
          const auto joint = std::find(msg.name.begin(), msg.name.end(), reference.name[i]);
          if (joint == msg.name.end()) { matched = false; break; }
          const auto j = static_cast<std::size_t>(joint - msg.name.begin());
          matched = j < msg.position_reference.size() && j < msg.velocity_reference.size() &&
              std::abs(msg.position_reference[j] - reference.positions[i]) < 1e-8 &&
              std::abs(msg.velocity_reference[j] - reference.velocities[i]) < 1e-8;
          const int modelIndex = core_->getRobotModel()->getJointIndex(reference.name[i]);
          require(modelIndex >= 6 && modelIndex < 18, "Postural reference contains an unknown actuated joint");
          changed |= std::abs(reference.positions[i] - core_->getRobotModel()->getStandUpJointPostion()(modelIndex)) > 1e-6 ||
                     std::abs(reference.velocities[i]) > 1e-6;
        }
        if (!matched) continue;
        ++matchedPostural;
        if (changed && (actual->contactMode == 9 || actual->contactMode == 6)) ++matchedPosturalChanges;
        lastAdoptedPosturalReceipt = std::max(lastAdoptedPosturalReceipt,
            std::min(recorded.received, actual->received));
        break;
      }
      if (matched) actual = actualPostureHistory.erase(actual);
      else ++actual;
    }
  }

  void clearReferenceEvidence() {
    poses.clear();
    forces.clear();
    posture = {};
    planned = {};
    poseHistory.clear();
    forceHistory.clear();
    postureHistory.clear();
    actualPostureHistory.clear();
    matchedPoses.clear();
    matchedForces.clear();
    matchedPoseChanges.clear();
    matchedForceChanges.clear();
    baselineForces.clear();
    publishedModes.clear();
    adoptedModes.clear();
    matchedPostural = 0;
    matchedPosturalChanges = 0;
    zeroSwingForces = 0;
    lastContactReceipt = {};
    lastAdoptedPosturalReceipt = {};
  }

  void setStandingBaseline() {
    for (const auto& foot : feet_) baselinePoses[foot] = core_->getRobotModel()->getFootPoseInWorld(foot);
    baselinePoses["waist"] = core_->getRobotModel()->getBasePoseInWorld();
  }

  void checkAdoptedTasks(ControllerFixture& controller) {
    if (controller.core->getControlMode() != Core::EXT) return;
    auto* id = controller.core->getIDProblem();
    const unsigned mode = actualContactMode();
    const bool diagonal = mode == 9 || mode == 6;
    const auto matchPose = [&](const std::string& name, const wolf_wbid::Cartesian::Ptr& task) {
      Eigen::Affine3d actual;
      task->getReference(actual);
      for (const auto& msg : poseHistory[name]) {
        const Eigen::Vector3d expected(msg.pose.position.x, msg.pose.position.y, msg.pose.position.z);
        const Eigen::Quaterniond rotation(msg.pose.orientation.w, msg.pose.orientation.x,
                                         msg.pose.orientation.y, msg.pose.orientation.z);
        Eigen::Matrix<double, 6, 1> velocity;
        velocity << msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z,
                    msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z;
        if ((actual.translation() - expected).norm() < 1e-8 &&
            (actual.linear() - rotation.toRotationMatrix()).norm() < 1e-8 &&
            (task->getCachedVelocityReference() - velocity).norm() < 1e-8) {
          ++matchedPoses[name];
          const bool swing = name != "waist" && !id->isContactEnabled(name);
          if (diagonal && (name == "waist" || swing) && baselinePoses.count(name) &&
              ((actual.matrix() - baselinePoses.at(name).matrix()).norm() > 1e-6 || velocity.norm() > 1e-6))
            ++matchedPoseChanges[name];
          return;
        }
      }
    };
    for (const auto& name : feet_) {
      matchPose(name, id->getFootTasks().at(name));
      const auto& actual = id->getWrenchTasks().at(name)->reference();
      for (const auto& msg : forceHistory[name]) {
        const Eigen::Vector3d expected(msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z);
        if ((actual - expected).norm() < 1e-8) {
          ++matchedForces[name];
          if (!baselineForces.count(name)) baselineForces[name] = actual;
          if (diagonal && (actual - baselineForces.at(name)).norm() > 1e-4) ++matchedForceChanges[name];
          break;
        }
      }
    }
    matchPose("waist", id->getWaistTask());
    if (publishedModes.count(mode)) adoptedModes.insert(mode);
    const auto& feet = controller.core->getRobotModel()->getFootNames();
    const auto& solvedForces = id->getContactWrenches();
    require(solvedForces.size() == feet.size(), "WBID contact solution dimensions");
    for (std::size_t i = 0; i < feet.size(); ++i) {
      require(solvedForces[i].allFinite(), "Nonfinite optimized WBID contact force");
      if (!id->isContactEnabled(feet[i])) {
        require(solvedForces[i].head<3>().norm() < 1e-6, "Swing contact retains a nonzero WBID force");
        ++zeroSwingForces;
      }
    }
  }

  bool everyReferenceApplied() const {
    if (matchedPostural == 0) return false;
    for (const auto& name : feet_) {
      if (!matchedPoses.count(name) || !matchedForces.count(name)) return false;
    }
    return matchedPoses.count("waist") != 0;
  }

  bool changedReferencesApplied(unsigned supportMode = 0) const {
    if (matchedPosturalChanges == 0 || !matchedPoseChanges.count("waist")) return false;
    const std::array<unsigned, 4> bits{8, 2, 4, 1};
    for (std::size_t i = 0; i < feet_.size(); ++i) {
      if (!(supportMode & bits[i]) && !matchedPoseChanges.count(feet_[i])) return false;
      if (!matchedForceChanges.count(feet_[i])) return false;
    }
    return true;
  }

  void reportChanges() const {
    std::cerr << "Changed reference receipts: postural=" << matchedPosturalChanges;
    for (const auto& item : matchedPoseChanges) std::cerr << " pose/" << item.first << '=' << item.second;
    for (const auto& item : matchedForceChanges) std::cerr << " force/" << item.first << '=' << item.second;
    std::cerr << " zero_swing=" << zeroSwingForces << '\n';
  }

  unsigned actualContactMode() const {
    unsigned mode = 0;
    const std::array<unsigned, 4> bits{8, 2, 4, 1};
    for (std::size_t i = 0; i < feet_.size(); ++i)
      if (core_->getIDProblem()->isContactEnabled(feet_[i])) mode |= bits[i];
    return mode;
  }

  template<class Message>
  static void remember(std::deque<Message>& history, const Message& msg) {
    history.push_back(msg);
    if (history.size() > 32) history.pop_front();
  }
  void recordPose(const std::string& name, const Cartesian& msg) {
    require(msg.header.frame_id == "world", "Planner Cartesian frame");
    const auto& q = msg.pose.orientation;
    require(std::abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) < 1e-6,
            "Planner Cartesian quaternion is not normalized");
    poses[name] = msg;
    remember(poseHistory[name], msg);
  }
  rclcpp::Client<ModeService>::SharedPtr mode;
  rclcpp::Subscription<wolf_msgs::msg::MpcObservation>::SharedPtr observation;
  std::vector<rclcpp::Subscription<Cartesian>::SharedPtr> cartesian;
  std::vector<rclcpp::Subscription<Wrench>::SharedPtr> wrenches;
  rclcpp::Subscription<Contacts>::SharedPtr contacts;
  rclcpp::Subscription<Postural>::SharedPtr postural;
  rclcpp::Subscription<wolf_msgs::msg::PosturalTask>::SharedPtr actualPostural;
  std::map<std::string, Cartesian> poses;
  std::map<std::string, Wrench> forces;
  std::map<std::string, std::deque<Cartesian>> poseHistory;
  std::map<std::string, std::deque<Wrench>> forceHistory;
  std::deque<TimedPostural> postureHistory;
  std::deque<TimedPosturalTelemetry> actualPostureHistory;
  std::map<std::string, std::size_t> matchedPoses, matchedForces;
  std::map<std::string, std::size_t> matchedPoseChanges, matchedForceChanges;
  std::map<std::string, Eigen::Affine3d> baselinePoses;
  std::map<std::string, Eigen::Vector3d> baselineForces;
  std::size_t matchedPostural = 0, matchedPosturalChanges = 0, zeroSwingForces = 0;
  std::set<unsigned> publishedModes, adoptedModes;
  Contacts planned;
  Clock::time_point lastContactReceipt{}, lastAdoptedPosturalReceipt{};
  Postural posture;
  std::size_t observations = 0, references = 0;
  double lastObservationTime = 0.0;
 private:
  Core* core_;
  const std::vector<std::string> feet_;
};

template<class Predicate, class Tick>
void spinUntil(rclcpp::executors::SingleThreadedExecutor& executor, Predicate predicate,
               Tick tick, double timeout, const std::string& description) {
  const auto start = Clock::now();
  while (rclcpp::ok() && age(start) < timeout) {
    executor.spin_some();
    tick();
    if (predicate()) return;
    std::this_thread::sleep_for(5ms);
  }
  throw std::runtime_error("Timed out: " + description);
}

bool requestMode(Observer& observer, const std::string& name,
                 rclcpp::executors::SingleThreadedExecutor& executor) {
  auto request = std::make_shared<ModeService::Request>();
  request->data = name;
  auto response = observer.mode->async_send_request(request);
  spinUntil(executor, [&] { return response.wait_for(0s) == std::future_status::ready; }, [] {}, 3.0, "mode service " + name);
  return response.get()->success;
}

#include "stream_loss_gate.h"

void run(const std::string& plannerType, const ModelFiles& files, std::size_t missingStream = 0) {
  require(plannerType == "default" || plannerType == "adaptive" || plannerType == "controller",
          "Expected default, adaptive, or controller");
  const auto& model = files.config;
  const auto testNamespace = "/wolf_planner_controller_validation_" + std::to_string(Clock::now().time_since_epoch().count());
  ControllerFixture controller(testNamespace, files);
  controller.checkBulkJointState();
  auto observer = std::make_shared<Observer>(testNamespace, *controller.core);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller.node->get_node_base_interface());
  executor.add_node(observer);
  spinUntil(executor, [&] { return observer->mode->service_is_ready(); }, [] {}, 5.0, "controller service discovery");
  require(!requestMode(*observer, "MPC", executor), "MPC entered before ACTIVE or reference adoption");
  controller.standUp();
  observer->setStandingBaseline();
  require(!requestMode(*observer, "MPC", executor), "MPC entered ACTIVE without references");
  std::cout << "PASS guarded MPC service rejects inactive and missing-reference entry" << std::endl;
  if (plannerType == "controller") {
    runScriptedReceiverGate(testNamespace, controller, *observer, executor,
                            referenceStreamNames(controller.feet).at(missingStream));
    std::cout << "NATIVE_CONTROLLER_RECEIVER PASS active_ticks=" << controller.activeTicks << std::endl;
    return;
  }

#ifndef WOLF_GATE_CONTROLLER_ONLY
  const auto testDir = std::filesystem::path(WOLF_PLANNER_TEST_DIR);
  auto task = readFile(model / "task.info");
  task = std::regex_replace(task, std::regex("modelFolderCppAd\\s+[^\\n]+"),
                            "modelFolderCppAd " + (testDir / "codegen" / model.filename()).string());
  task = std::regex_replace(task, std::regex("(printSolverStatistics\\s+)true"), "$1false");
  task = std::regex_replace(task, std::regex("(verboseCppAd\\s+)true"), "$1false");
  const auto taskFile = testDir / (model.filename().string() + "_task.info");
  std::ofstream(taskFile) << task;
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("task_file", taskFile.string()),
    rclcpp::Parameter("codegen_cache_directory", (testDir / "codegen").string()),
    rclcpp::Parameter("urdf_file", files.plannerUrdf().string()),
    rclcpp::Parameter("reference_file", (model / "reference.info").string()),
    rclcpp::Parameter("gait_file", (model / "gait.info").string()),
    rclcpp::Parameter("planner_type", plannerType), rclcpp::Parameter("autostart", true),
    rclcpp::Parameter("allow_goal_commands", false), rclcpp::Parameter("velocity_gait", "trot"),
    rclcpp::Parameter("idle_gait", "stance"),
    rclcpp::Parameter("visualize", false), rclcpp::Parameter("startup_timeout", 20.0),
    rclcpp::Parameter("observation_timeout", 0.5)});
  auto node = std::make_shared<rclcpp::Node>("wolf_planner", testNamespace, options);
  auto planner = std::make_unique<wolf_planner::WolfPlannerRos>(node);
  require(planner->init(), "Planner initialization failed");
  executor.add_node(node);
  auto tick = [&] {
    controller.sample(controller.up, controller.core->getRobotModel()->getStandUpHeight());
    controller.tick();
    require(controller.core->getStateMachine()->getCurrentState() == StateMachine::ACTIVE,
            "Controller left ACTIVE while planner references were live");
  };
  spinUntil(executor, [&] { return controller.core->getControlMode() == Core::EXT && observer->references >= 80; },
            tick, 35.0, "actual controller MPC activation and live references");
  require(observer->observations > 0, "No actual controller observations received");
  require(controller.core->getIDProblem()->externalMpcReferencesReady(0.5), "WBID reference receivers are not fresh");
  std::cout << "PASS actual planner -> controller service -> EXT; real observations=" << observer->observations
            << " references=" << observer->references << std::endl;

  bool walking = false;
  auto checkedTick = [&] {
    std::array<double, 6> selected{};
    if (walking) { selected[0] = 0.06; selected[5] = 0.05; }
    // Exercise the real selected-command publisher. Device priority arbitration
    // is covered independently by the controller's actual plugin/DDS tests.
    controller.wrapper->publishSelectedTwist(selected);
    tick();
    observer->checkAdoptedTasks(controller);
  };
  spinUntil(executor, [&] { return observer->everyReferenceApplied() && observer->adoptedModes.count(15); },
            checkedTick, 5.0, "every real Cartesian, wrench and named postural task applies planner references");
  std::cout << "PASS five Cartesian tasks, four wrench tasks, named postural task and STANCE contact adoption" << std::endl;
  require(node->count_subscribers(testNamespace + "/wolf_planner/gait") == 0,
          "Managed planner exposed a manual gait bypass");
  walking = true;
  spinUntil(executor, [&] { return observer->adoptedModes.count(9) && observer->adoptedModes.count(6) &&
                                  observer->changedReferencesApplied(); },
            checkedTick, 15.0, "named LF/RH and RF/LH diagonal contact adoption by WBID");
  require(observer->zeroSwingForces > 0, "No swing-force constraint was exercised");
  std::cout << "PASS both diagonal WBID contact sets, changed foot/postural/force references, finite torques, zero swing forces; checks="
            << observer->zeroSwingForces << std::endl;
  controller.reportSolverAudit();

  walking = false;
  const auto stoppingTicks = controller.activeTicks;
  spinUntil(executor, [&] { return observer->actualContactMode() == 15 &&
                                  controller.activeTicks >= stoppingTicks + 10; },
            checkedTick, 15.0, "zero selected command schedules stance in real WBID");
  const auto stoppedSwingChecks = observer->zeroSwingForces;
  walking = true;
  spinUntil(executor, [&] { return observer->zeroSwingForces > stoppedSwingChecks + 20 &&
                                  observer->actualContactMode() != 15; },
            checkedTick, 15.0, "fresh selected command restarts the managed gait");
  std::cout << "PASS real selected Twist publisher starts trot, zero returns WBID to stance, fresh command restarts" << std::endl;

  planner.reset();
  executor.remove_node(node);
  spinUntil(executor, [&] { return controller.watchdogAnomaly; }, [&] { controller.tick(); }, 3.0,
            "controller watchdog ANOMALY after planner destruction");
  require(controller.core->getRequestedControlMode() == Core::WPG, "Watchdog did not cancel EXT request");
  std::cout << "PASS stale planner stream triggers real controller ANOMALY and cancels EXT" << std::endl;
  std::cout << "NATIVE_CONTROLLER_SMOKE PASS plugin=" << plannerType << " active_ticks=" << controller.activeTicks << std::endl;
#endif
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int status = 0;
#ifdef WOLF_GATE_CONTROLLER_ONLY
  try {
    const auto files = modelFiles(argc, argv, 1);
    for (std::size_t stream = 0; stream < kReferenceStreamCount; ++stream) run("controller", files, stream);
    std::cout << "REFERENCE_STREAM_MATRIX PASS cases=" << kReferenceStreamCount << std::endl;
  }
#else
  try { run(argc > 1 ? argv[1] : "default", modelFiles(argc, argv, argc > 1 ? 2 : 1)); }
#endif
  catch (const std::exception& error) { std::cerr << "NATIVE_CONTROLLER_SMOKE FAIL: " << error.what() << std::endl; status = 1; }
  rclcpp::shutdown();
  return status;
}

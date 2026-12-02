/* SPDX-License-Identifier: BSD-3-Clause */
#pragma once

// Included after the shared controller fixture and observer in smoke.cpp. This
// gate uses the real ROS receivers, state machine and WBID solver; only the
// measured state and reference producer are deterministic test inputs.
constexpr std::size_t kReferenceStreamCount = 11;

std::vector<std::string> referenceStreamNames(const std::vector<std::string>& feet) {
  std::vector<std::string> names;
  for (const auto& foot : feet) {
    names.push_back(foot);
    names.push_back(foot + "_wrench");
  }
  names.insert(names.end(), {"waist", "postural", "contacts"});
  require(names.size() == kReferenceStreamCount, "Expected ten WBID streams and one contact schedule");
  return names;
}

/** A deterministic command source for isolating the actual WBID receiver gate. */
class ScriptedReferences : public rclcpp::Node {
 public:
  ScriptedReferences(const std::string& testNamespace, Core& core)
      : Node("scripted_references", testNamespace), core_(core),
        feet_(wolf_controller::mpc_contract::canonicalLegOrder(core.getRobotModel()->getFootNames())) {
    for (const auto& foot : feet_) {
      posePublishers_[foot] = create_publisher<Cartesian>("wolf_controller/reference/" + foot, 1);
      forcePublishers_[foot] = create_publisher<Wrench>("wolf_controller/reference/" + foot + "_wrench", 1);
    }
    posePublishers_["waist"] = create_publisher<Cartesian>("wolf_controller/reference/waist", 1);
    postural_ = create_publisher<Postural>("wolf_controller/reference/postural", 1);
    contacts_ = create_publisher<Contacts>("wolf_controller/reference/contacts", 1);
  }

  void publish(unsigned mode, const std::string& omitted = {}) {
    ++publications_;
    const std::array<unsigned, 4> bits{8, 2, 4, 1};
    std_msgs::msg::Header header;
    header.frame_id = "world";
    header.stamp = now();
    unsigned supporting = 0;
    for (unsigned bit : bits) if (mode & bit) ++supporting;
    require(supporting > 0, "Scripted fixture needs support contacts");
    for (std::size_t i = 0; i < feet_.size(); ++i) {
      const auto& foot = feet_[i];
      const auto pose = core_.getRobotModel()->getFootPoseInWorld(foot);
      Cartesian reference;
      reference.header = header;
      reference.pose.position.x = pose.translation().x() + 0.001 * (i + 1);
      reference.pose.position.y = pose.translation().y();
      reference.pose.position.z = pose.translation().z() + ((mode & bits[i]) ? 0.0 : 0.01);
      const Eigen::Quaterniond rotation(pose.linear());
      reference.pose.orientation.x = rotation.x(); reference.pose.orientation.y = rotation.y();
      reference.pose.orientation.z = rotation.z(); reference.pose.orientation.w = rotation.w();
      reference.twist.linear.x = 0.002 * (i + 1);
      if (omitted != foot) posePublishers_.at(foot)->publish(reference);
      Wrench force;
      force.header = header;
      force.wrench.force.z = (mode & bits[i]) ? core_.getRobotModel()->getMass() * 9.81 / supporting : 0.0;
      if (omitted != foot + "_wrench") forcePublishers_.at(foot)->publish(force);
    }
    Cartesian base;
    base.header = header;
    const auto pose = core_.getRobotModel()->getBasePoseInWorld();
    base.pose.position.x = pose.translation().x(); base.pose.position.y = pose.translation().y();
    base.pose.position.z = pose.translation().z() + 0.001;
    const Eigen::Quaterniond rotation(pose.linear());
    base.pose.orientation.x = rotation.x(); base.pose.orientation.y = rotation.y();
    base.pose.orientation.z = rotation.z(); base.pose.orientation.w = rotation.w();
    base.twist.angular.z = 0.002;
    if (omitted != "waist") posePublishers_.at("waist")->publish(base);
    Postural posture;
    posture.header = header;
    posture.name = core_.getRobotModel()->getJointNames();
    std::reverse(posture.name.begin(), posture.name.end());  // Exercise name-based reordering.
    for (const auto& name : posture.name) {
      const int index = core_.getRobotModel()->getJointIndex(name);
      // Unique values distinguish continued adoption from repeated telemetry of
      // an old reference while other channels advance.
      posture.positions.push_back(core_.getRobotModel()->getStandUpJointPostion()(index) +
                                  0.001 + 1e-6 * publications_);
      posture.velocities.push_back(0.002);
    }
    if (omitted != "postural") postural_->publish(posture);
    Contacts contacts;
    contacts.header = header;
    contacts.name = {feet_[3], feet_[0], feet_[2], feet_[1]};
    for (const auto& foot : contacts.name) {
      const auto i = std::find(feet_.begin(), feet_.end(), foot) - feet_.begin();
      contacts.des_contact.push_back((mode & bits[i]) != 0);
    }
    if (omitted != "contacts") contacts_->publish(contacts);
  }
 private:
  Core& core_;
  const std::vector<std::string> feet_;
  std::map<std::string, rclcpp::Publisher<Cartesian>::SharedPtr> posePublishers_;
  std::map<std::string, rclcpp::Publisher<Wrench>::SharedPtr> forcePublishers_;
  rclcpp::Publisher<Postural>::SharedPtr postural_;
  rclcpp::Publisher<Contacts>::SharedPtr contacts_;
  std::size_t publications_ = 0;
};

struct StreamFreshness {
  bool omittedNearExpiry = false;
  bool othersFresh = true;
  std::string diagnostic;
};

StreamFreshness referenceFreshness(ControllerFixture& controller, const Observer& observer,
                                 const std::string& omitted) {
  StreamFreshness result;
  const auto observe = [&](const std::string& name, bool beforeExpiry, bool fresh) {
    if (name == omitted) result.omittedNearExpiry = !beforeExpiry;
    else result.othersFresh = result.othersFresh && fresh;
    result.diagnostic += name + "(before_expiry=" + std::to_string(beforeExpiry) +
                         ",fresh=" + std::to_string(fresh) + ") ";
  };
  const auto task = [&](const std::string& name, const auto& receiver) {
    observe(name, receiver->hasFreshExternalReference(450000000),
            receiver->hasFreshExternalReference(500000000));
  };
  auto* id = controller.core->getIDProblem();
  for (const auto& foot : controller.feet) {
    task(foot, id->getFootTasks().at(foot));
    task(foot + "_wrench", id->getWrenchTasks().at(foot));
  }
  task("waist", id->getWaistTask());
  // Postural has no public task getter: match its real adopted telemetry to
  // uniquely changing named references. Contact receipts complement the actual
  // WBID contact adoption asserted before the loss phase.
  const double posturalAge = age(observer.lastAdoptedPosturalReceipt);
  const double contactAge = age(observer.lastContactReceipt);
  observe("postural", posturalAge < 0.45, posturalAge < 0.1);
  observe("contacts", contactAge < 0.45, contactAge < 0.1);
  result.diagnostic += "postural_age=" + std::to_string(posturalAge) +
                       " contact_age=" + std::to_string(contactAge);
  return result;
}

void admitScriptedMpc(ControllerFixture& controller, Observer& observer,
                     rclcpp::executors::SingleThreadedExecutor& executor,
                     ScriptedReferences& source) {
  spinUntil(executor, [&] { return controller.core->getIDProblem()->externalMpcReferencesReady(0.5); },
            [&] { source.publish(15); }, 5.0, "actual WBID receives all scripted references");
  require(!requestMode(observer, "MPC", executor), "MPC entered before controller-thread contact adoption");
  controller.wrapper->updateExternalReferences();
  require(requestMode(observer, "MPC", executor), "MPC refused complete controller-adopted references");
}

void runScriptedReceiverGate(const std::string& testNamespace, ControllerFixture& controller,
                            Observer& observer, rclcpp::executors::SingleThreadedExecutor& executor,
                            const std::string& omitted) {
  const auto streams = referenceStreamNames(controller.feet);
  require(std::find(streams.begin(), streams.end(), omitted) != streams.end(), "Unknown omitted reference stream");
  std::cout << "REFERENCE_STREAM_CASE " << omitted << std::endl;
  auto source = std::make_shared<ScriptedReferences>(testNamespace, *controller.core);
  executor.add_node(source);
  admitScriptedMpc(controller, observer, executor, *source);
  std::cout << "PASS complete WBID receipts require actual controller-thread adoption before MPC entry" << std::endl;
  for (unsigned mode : {15u, 9u, 6u}) {
    const auto initialTicks = controller.activeTicks;
    try {
      spinUntil(executor, [&] { return observer.adoptedModes.count(mode) && observer.everyReferenceApplied() &&
                                      (mode == 15 || observer.changedReferencesApplied(mode)) &&
                                      controller.activeTicks >= initialTicks + 8; },
        [&] {
          source->publish(mode);
          controller.sample(controller.up, controller.core->getRobotModel()->getStandUpHeight());
          controller.tick();
          require(controller.core->getStateMachine()->getCurrentState() == StateMachine::ACTIVE,
                  "Controller left ACTIVE during scripted WBID receiver gate");
          observer.checkAdoptedTasks(controller);
        }, 3.0, "scripted named contact mode " + std::to_string(mode));
    } catch (...) {
      observer.reportChanges();
      throw;
    }
    std::cout << "PASS actual WBID contact mode " << mode << " with finite torques" << std::endl;
  }
  require(observer.changedReferencesApplied() && observer.zeroSwingForces > 0,
          "Scripted gate did not apply changed task values and swing-force constraints");
  std::cout << "PASS shuffled names: STANCE and both diagonals, changed references, finite torques and zero swing forces" << std::endl;
  controller.reportSolverAudit();
  StreamFreshness atStop;
  spinUntil(executor, [&] { return controller.watchdogAnomaly; },
    [&] {
      source->publish(6, omitted);
      // Capture immediately before the watchdog: its fault path deliberately
      // invalidates all channels. The 450 ms observation bound allows crossing
      // the 500 ms watchdog threshold between this snapshot and the core check.
      const auto before = referenceFreshness(controller, observer, omitted);
      controller.tick();
      if (controller.watchdogAnomaly) atStop = before;
    }, 3.0, "isolated stream loss: " + omitted);
  require(controller.core->getRequestedControlMode() == Core::WPG &&
          atStop.omittedNearExpiry && atStop.othersFresh,
          "Dropout was not isolated to " + omitted + " immediately before the stop: " + atStop.diagnostic);
  // Healthy WBID callbacks may refill their new generation after a contact-only
  // fault. They must never restore MPC readiness without a fresh contact stream.
  if (omitted != "contacts")
    require(!controller.core->getIDProblem()->externalMpcReferencesReady(0.5),
            "Emergency stop retained a ready WBID reference generation");
  require(!requestMode(observer, "MPC", executor), "MPC request succeeded after dropout without clean rearm");
  std::cout << "PASS isolated " << omitted << " expiry triggers ANOMALY/WPG and prevents stale MPC restart" << std::endl;

  // Stop the old producer before rearming. Each matrix case also owns a fresh
  // core instance; this second entry checks reuse of the same instance and the
  // generation barrier, not merely a clean process with no old references.
  executor.remove_node(source);
  source.reset();
  controller.wrapper->setActive(false);
  controller.wrapper->setActive(true);
  controller.watchdogAnomaly = false;
  // IDLE must already expose the completed fault posture reset. Send UP
  // immediately, before the next core tick; deferred exit work must not erase
  // a fresh rearm command that arrived after the visible state transition.
  require(controller.core->getStateMachine()->getCurrentState() == StateMachine::IDLE &&
          controller.core->getPosture() == Core::posture_t::DOWN,
          "Fault transition exposed IDLE before resetting posture to DOWN");
  controller.standUp();
  require(!requestMode(observer, "MPC", executor), "ACTIVE controller reused stale references after rearm");
  // The stale-entry probe drains the observer while the old producer is gone.
  // Evidence from that generation must not satisfy the fresh-source checks.
  observer.clearReferenceEvidence();
  source = std::make_shared<ScriptedReferences>(testNamespace, *controller.core);
  executor.add_node(source);
  admitScriptedMpc(controller, observer, executor, *source);
  const auto rearmTicks = controller.activeTicks;
  spinUntil(executor, [&] { return controller.core->getControlMode() == Core::EXT &&
                                  observer.actualContactMode() == 15 &&
                                  observer.everyReferenceApplied() &&
                                  controller.activeTicks >= rearmTicks + 8; },
    [&] {
      source->publish(15);
      controller.sample(controller.up, controller.core->getRobotModel()->getStandUpHeight());
      controller.tick();
      require(controller.core->getStateMachine()->getCurrentState() == StateMachine::ACTIVE,
              "Rearmed controller left ACTIVE with a fresh complete reference set");
      observer.checkAdoptedTasks(controller);
    }, 3.0, "fresh complete references reenter actual MPC after " + omitted + " loss");
  std::cout << "REFERENCE_STREAM_PASS " << omitted << " isolated_loss=1 stale_rejected=1 rearm_adopted=1" << std::endl;
  executor.remove_node(source);
}

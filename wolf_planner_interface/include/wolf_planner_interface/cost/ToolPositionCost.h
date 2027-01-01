// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cmath>
#include <memory>
#include <stdexcept>

#include <ocs2_core/cost/StateCost.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <ocs2_robotic_tools/end_effector/EndEffectorKinematics.h>

namespace wolf_planner {

class ToolPositionReference final : public ocs2::SolverSynchronizedModule {
 public:
  struct Target {
    Eigen::Vector3d position;
    bool baseRelative;
  };

  void setTarget(const Target& target) {
    std::atomic_store(&pending_, std::make_shared<const Target>(target));
  }
  void clear() { std::atomic_store(&pending_, std::shared_ptr<const Target>()); }
  const std::shared_ptr<const Target>& getTarget() const { return active_; }

  void preSolverRun(ocs2::scalar_t, ocs2::scalar_t, const ocs2::vector_t&,
                    const ocs2::ReferenceManagerInterface&) override {
    active_ = std::atomic_load(&pending_);
  }
  void postSolverRun(const ocs2::PrimalSolution&) override {}

 private:
  std::shared_ptr<const Target> pending_;
  std::shared_ptr<const Target> active_;
};

/** Cartesian position tracking of the tool pose represented by the target state. */
class ToolPositionCost final : public ocs2::StateCost {
 public:
  ToolPositionCost(const ocs2::EndEffectorKinematics<ocs2::scalar_t>& tool, double weight,
                   std::shared_ptr<const ToolPositionReference> reference)
      : tool_(tool.clone()), weight_(weight), reference_(std::move(reference)) {
    if (tool_->getIds().size() != 1 || !std::isfinite(weight_) || weight_ <= 0.0) {
      throw std::invalid_argument("Tool position cost requires one frame and a positive finite weight");
    }
  }

  ToolPositionCost* clone() const override { return new ToolPositionCost(*tool_, weight_, reference_); }

  ocs2::scalar_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state,
                          const ocs2::TargetTrajectories& targets, const ocs2::PreComputation&) const override {
    return 0.5 * weight_ * (tool_->getPosition(state).front() - desiredPosition(time, targets)).squaredNorm();
  }

  ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(
      ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::TargetTrajectories& targets,
      const ocs2::PreComputation&) const override {
    const auto linear = tool_->getPositionLinearApproximation(state).front();
    const Eigen::Vector3d error = linear.f - desiredPosition(time, targets);
    auto cost = ocs2::ScalarFunctionQuadraticApproximation::Zero(state.size(), 0);
    cost.f = 0.5 * weight_ * error.squaredNorm();
    cost.dfdx = weight_ * linear.dfdx.transpose() * error;
    cost.dfdxx = weight_ * linear.dfdx.transpose() * linear.dfdx;
    return cost;
  }

 private:
  Eigen::Vector3d desiredPosition(ocs2::scalar_t time, const ocs2::TargetTrajectories& targets) const {
    const auto& goal = reference_->getTarget();
    if (goal && !goal->baseRelative) return goal->position;
    const auto desired = targets.getDesiredState(time);
    if (!goal) return tool_->getPosition(desired).front();
    const Eigen::Vector3d zyx = desired.segment<3>(9);
    return desired.segment<3>(6) + ocs2::getRotationMatrixFromZyxEulerAngles(zyx) * goal->position;
  }

  const std::unique_ptr<ocs2::EndEffectorKinematics<ocs2::scalar_t>> tool_;
  const double weight_;
  const std::shared_ptr<const ToolPositionReference> reference_;
};

}  // namespace wolf_planner

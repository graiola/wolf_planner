// SPDX-License-Identifier: BSD-3-Clause
// End-to-end regression of the extracted numerical backend, independent of ROS.
#include <cmath>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <unistd.h>

#include <ocs2_core/automatic_differentiation/CppAdInterface.h>
#include <ocs2_core/cost/QuadraticStateCost.h>
#include <ocs2_core/cost/QuadraticStateInputCost.h>
#include <ocs2_core/dynamics/LinearSystemDynamics.h>
#include <ocs2_core/initialization/DefaultInitializer.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>
#include <ocs2_sqp/SqpSolver.h>

namespace {
using namespace ocs2;

void require(bool condition, const std::string& description) {
  if (!condition) throw std::runtime_error(description);
}

void testExecutableIdentity(const char* executable) {
  const auto absolute = std::filesystem::canonical(executable).string();
  std::string observed;
  // Exercise the real CppADCodeGen process launcher. Its former basename-only
  // argv[0] made GCC discover cc1 through a different compiler on PATH.
  CppAD::cg::system::callExecutable(absolute, {"--print-executable-identity"}, &observed, nullptr);
  require(observed == absolute, "CppADCodeGen lost the absolute executable identity");
}

PrimalSolution solveLqr(bool feedback, size_t threads) {
  // x_dot = u, Q = R = Qf = 1: continuous optimal x(t)=exp(-t), u(t)=-exp(-t).
  OptimalControlProblem problem;
  problem.dynamicsPtr = std::make_unique<LinearSystemDynamics>(matrix_t::Zero(1, 1), matrix_t::Identity(1, 1));
  problem.costPtr->add("tracking", std::make_unique<QuadraticStateInputCost>(matrix_t::Identity(1, 1), matrix_t::Identity(1, 1)));
  problem.finalCostPtr->add("terminal", std::make_unique<QuadraticStateCost>(matrix_t::Identity(1, 1)));
  auto reference = std::make_shared<ReferenceManager>(
      TargetTrajectories({0.0}, {vector_t::Zero(1)}, {vector_t::Zero(1)}));
  sqp::Settings settings;
  settings.dt = 0.01;
  settings.nThreads = threads;
  settings.threadPriority = 0;
  settings.useFeedbackPolicy = feedback;
  settings.printSolverStatistics = false;
  DefaultInitializer initializer(1);
  SqpSolver solver(settings, problem, initializer);
  solver.setReferenceManager(reference);
  solver.run(0.0, vector_t::Ones(1), 1.0);
  auto solution = solver.primalSolution(1.0);
  require(solution.timeTrajectory_.size() > 90, "SQP produced a truncated horizon");
  require(std::abs(solution.inputTrajectory_.front()[0] + 1.0) < 0.02, "SQP initial input disagrees with analytic LQR");
  require(std::abs(solution.stateTrajectory_.back()[0] - std::exp(-1.0)) < 0.01, "SQP final state disagrees with analytic LQR");
  require(solver.getIterationsLog().back().dynamicsViolationSSE < 1e-10, "SQP dynamics defects exceed tolerance");
  for (const auto& state : solution.stateTrajectory_) require(state.allFinite(), "SQP non-finite state");
  for (const auto& input : solution.inputTrajectory_) require(input.allFinite(), "SQP non-finite input");

  // Exercise shifted-horizon warm start (the runtime MPC path).
  solver.run(0.1, vector_t::Constant(1, std::exp(-0.1)), 1.1);
  auto shifted = solver.primalSolution(1.1);
  require(std::abs(shifted.inputTrajectory_.front()[0] + std::exp(-0.1)) < 0.02, "SQP warm-started input is incorrect");
  require(solver.getIterationsLog().back().dynamicsViolationSSE < 1e-10, "Warm-started SQP violates dynamics");
  return solution;
}

class SwitchedInputConstraint final : public StateInputConstraint {
 public:
  explicit SwitchedInputConstraint(const ReferenceManagerInterface& reference)
      : StateInputConstraint(ConstraintOrder::Linear), reference_(reference) {}
  SwitchedInputConstraint* clone() const override { return new SwitchedInputConstraint(*this); }
  size_t getNumConstraints(scalar_t) const override { return 1; }
  vector_t getValue(scalar_t time, const vector_t&, const vector_t& input, const PreComputation&) const override {
    return vector_t::Constant(1, input[inactiveInput(time)]);
  }
  VectorFunctionLinearApproximation getLinearApproximation(scalar_t time, const vector_t&, const vector_t& input,
                                                           const PreComputation&) const override {
    auto approximation = VectorFunctionLinearApproximation::Zero(1, 1, 2);
    approximation.f[0] = input[inactiveInput(time)];
    approximation.dfdu(0, inactiveInput(time)) = 1.0;
    return approximation;
  }
 private:
  size_t inactiveInput(scalar_t time) const { return 1 - reference_.getModeSchedule().modeAtTime(time); }
  const ReferenceManagerInterface& reference_;
};

PrimalSolution solveSwitchedEquality(bool project) {
  // Two interchangeable inputs, one forced to zero. Their roles switch at t=0.5.
  // The analytic state remains exp(-t); this exercises contact-like mode changes,
  // event transcription, equality projection and the explicit HPIPM equality path.
  auto reference = std::make_shared<ReferenceManager>(
      TargetTrajectories({0.0}, {vector_t::Zero(1)}, {vector_t::Zero(2)}), ModeSchedule({0.5}, {0, 1}));
  OptimalControlProblem problem;
  problem.dynamicsPtr = std::make_unique<LinearSystemDynamics>(
      matrix_t::Zero(1, 1), matrix_t::Ones(1, 2), matrix_t::Identity(1, 1));
  problem.costPtr->add("tracking", std::make_unique<QuadraticStateInputCost>(matrix_t::Identity(1, 1), matrix_t::Identity(2, 2)));
  problem.finalCostPtr->add("terminal", std::make_unique<QuadraticStateCost>(matrix_t::Identity(1, 1)));
  problem.equalityConstraintPtr->add("contact", std::make_unique<SwitchedInputConstraint>(*reference));
  sqp::Settings settings;
  settings.dt = 0.01;
  settings.nThreads = 2;
  settings.threadPriority = 0;
  settings.projectStateInputEqualityConstraints = project;
  DefaultInitializer initializer(2);
  SqpSolver solver(settings, problem, initializer);
  solver.setReferenceManager(reference);
  solver.run(0.0, vector_t::Ones(1), 1.0);
  auto solution = solver.primalSolution(1.0);
  require(!solution.postEventIndices_.empty(), "SQP dropped the contact-mode switching event");
  require(std::abs(solution.stateTrajectory_.back()[0] - std::exp(-1.0)) < 0.01, "Switched equality solution disagrees with analytic LQR");
  require(solver.getIterationsLog().back().equalityConstraintsSSE < 1e-10, "SQP violates contact-like equality constraints");
  require(solver.getIterationsLog().back().dynamicsViolationSSE < 1e-10, "Switched equality solution violates dynamics");
  for (size_t i = 0; i < solution.inputTrajectory_.size(); ++i) {
    const auto time = solution.timeTrajectory_[i];
    if (std::abs(time - 0.5) < 1e-8) continue;  // The two event-side samples have distinct active modes.
    const size_t inactive = 1 - reference->getModeSchedule().modeAtTime(time);
    require(std::abs(solution.inputTrajectory_[i][inactive]) < 1e-8, "Inactive contact-like input is nonzero");
  }
  return solution;
}

void testCppAdCodeGeneration() {
  const auto folder = std::filesystem::temp_directory_path() / ("wolf_mpc_ad_test_" + std::to_string(getpid()));
  struct Cleanup {
    std::filesystem::path path;
    ~Cleanup() { std::error_code error; std::filesystem::remove_all(path, error); }
  } cleanup{folder};
  CppAdInterface model([](const ad_vector_t& x, ad_vector_t& y) {
    y.resize(1);
    y[0] = x[0] * x[0] + CppAD::sin(x[1]);
  }, 2, "numerical_regression", folder.string());
  model.createModels(CppAdInterface::ApproximationOrder::Second, false);
  vector_t x(2); x << 2.0, 0.3;
  require(std::abs(model.getFunctionValue(x)[0] - (4.0 + std::sin(0.3))) < 1e-12, "CppAD generated value mismatch");
  const auto jacobian = model.getJacobian(x);
  require(std::abs(jacobian(0, 0) - 4.0) < 1e-12 && std::abs(jacobian(0, 1) - std::cos(0.3)) < 1e-12,
          "CppAD generated Jacobian mismatch");
  const auto hessian = model.getHessian(size_t(0), x);
  require(std::abs(hessian(0, 0) - 2.0) < 1e-12 && std::abs(hessian(1, 1) + std::sin(0.3)) < 1e-12,
          "CppAD generated Hessian mismatch");
  // A single residual puts every sparse entry in the final Jacobian row. This
  // exercises the bounds check at the end of sparse Gauss-Newton accumulation.
  const auto residual = model.getFunctionValue(x);
  const auto gaussNewton = model.getGaussNewtonApproximation(x);
  require(std::abs(gaussNewton.f - 0.5 * residual.squaredNorm()) < 1e-12,
          "Single-row Gauss-Newton value mismatch");
  require(gaussNewton.dfdx.isApprox(jacobian.transpose() * residual, 1e-12),
          "Single-row Gauss-Newton gradient mismatch");
  require(gaussNewton.dfdxx.isApprox(jacobian.transpose() * jacobian, 1e-12),
          "Single-row Gauss-Newton Hessian mismatch");

  // Multiple sparse rows, a constant residual, and two nonzeros in the final
  // row independently check that row boundaries and the last entry are handled.
  CppAdInterface residualModel([](const ad_vector_t& v, ad_vector_t& y) {
    y.resize(4);
    y[0] = v[0] * v[1];
    y[1] = 7.0;
    y[2] = CppAD::sin(v[1]) + v[2] * v[2];
    y[3] = 3.0 * v[0] - 4.0 * v[2];
  }, 3, "gauss_newton_regression", folder.string());
  residualModel.createModels(CppAdInterface::ApproximationOrder::First, false);
  vector_t v(3); v << 2.0, 0.3, -0.4;
  vector_t expectedResidual(4);
  expectedResidual << v[0] * v[1], 7.0, std::sin(v[1]) + v[2] * v[2], 3.0 * v[0] - 4.0 * v[2];
  matrix_t expectedJacobian = matrix_t::Zero(4, 3);
  expectedJacobian(0, 0) = v[1]; expectedJacobian(0, 1) = v[0];
  expectedJacobian(2, 1) = std::cos(v[1]); expectedJacobian(2, 2) = 2.0 * v[2];
  expectedJacobian(3, 0) = 3.0; expectedJacobian(3, 2) = -4.0;
  const auto sparseGaussNewton = residualModel.getGaussNewtonApproximation(v);
  require(std::abs(sparseGaussNewton.f - 0.5 * expectedResidual.squaredNorm()) < 1e-12,
          "Multi-row Gauss-Newton value mismatch");
  require(sparseGaussNewton.dfdx.isApprox(expectedJacobian.transpose() * expectedResidual, 1e-12),
          "Multi-row Gauss-Newton gradient mismatch");
  require(sparseGaussNewton.dfdxx.isApprox(expectedJacobian.transpose() * expectedJacobian, 1e-12),
          "Multi-row Gauss-Newton Hessian mismatch");
}
}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && std::string(argv[1]) == "--print-executable-identity") {
    std::cout << argv[0];
    return 0;
  }
  try {
    testExecutableIdentity(argv[0]);
    const auto serial = solveLqr(true, 1);
    const auto parallel = solveLqr(true, 2);
    const auto feedforward = solveLqr(false, 1);
    require(serial.timeTrajectory_ == parallel.timeTrajectory_, "Thread count changed the time grid");
    require(serial.timeTrajectory_ == feedforward.timeTrajectory_, "Policy type changed the time grid");
    for (size_t i = 0; i < serial.stateTrajectory_.size(); ++i) {
      require(serial.stateTrajectory_[i].isApprox(parallel.stateTrajectory_[i], 1e-10), "Thread count changed the numerical solution");
      require(serial.stateTrajectory_[i].isApprox(feedforward.stateTrajectory_[i], 1e-10), "Policy type changed the nominal trajectory");
    }
    const auto& nominal = serial.stateTrajectory_.front();
    require((serial.controllerPtr_->computeInput(0.0, nominal) - feedforward.controllerPtr_->computeInput(0.0, nominal)).norm() < 1e-10,
            "Feedback/feedforward nominal input mismatch");
    const auto projected = solveSwitchedEquality(true);
    const auto explicitEquality = solveSwitchedEquality(false);
    require(projected.timeTrajectory_ == explicitEquality.timeTrajectory_, "Equality projection changed the time grid");
    for (size_t i = 0; i < projected.stateTrajectory_.size(); ++i) {
      require(projected.stateTrajectory_[i].isApprox(explicitEquality.stateTrajectory_[i], 1e-8), "Projected/explicit equality solutions disagree");
    }
    testCppAdCodeGeneration();
    std::cout << "PASS: analytic SQP, warm start, parallel determinism, policy equivalence, switched equalities, CppAD executable identity and cold-generated derivatives/Gauss-Newton\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}

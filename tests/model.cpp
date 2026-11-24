// SPDX-License-Identifier: BSD-3-Clause
// Exercise the actual Wolf model and SQP solve without requiring ROS.
#include <pinocchio/fwd.hpp>
#include <wolf_planner_interface/LeggedInterface.h>
#include <wolf_planner_interface/SafetyChecker.h>
#include <wolf_planner_adaptive/AdaptivePlannerRobotInterface.h>
#include <wolf_planner_adaptive/AdaptivePlannerReferenceManager.h>
#include <wolf_planner_adaptive/AdaptivePlannerPreComputation.h>
#include <ocs2_sqp/SqpSolver.h>
#include <ocs2_core/PreComputation.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <regex>
#include <stdexcept>
#include <unistd.h>

namespace {
using namespace ocs2;
void require(bool condition, const char* description) {
  if (!condition) throw std::runtime_error(description);
}
std::string readText(const std::filesystem::path& path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("Cannot read " + path.string());
  return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

void checkAdaptivePlane(wolf_planner::LeggedInterface& model,
    ocs2::legged_robot::AdaptivePlannerReferenceManager& manager,
    const vector_t& state, const vector_t& input) {
  using namespace ocs2::legged_robot;
  const vector3_t normal = vector3_t(0.2, -0.3, 1.0).normalized();
  const vector3_t center(0.8, -0.5, 0.35);
  const scalar_t offset = normal.dot(center);
  class PlaneSample final : public SolverSynchronizedModule {
   public:
    PlaneSample(std::shared_ptr<TerrainEstimator> terrain, vector3_t n, vector3_t c)
        : terrain_(std::move(terrain)), normal_(std::move(n)), center_(std::move(c)) {}
    void preSolverRun(scalar_t, scalar_t, const vector_t&, const ReferenceManagerInterface&) override {
      terrain_->setTerrainNormal(normal_);
      terrain_->setTerrainCenter(center_);
    }
    void postSolverRun(const PrimalSolution&) override {}
   private:
    std::shared_ptr<TerrainEstimator> terrain_;
    vector3_t normal_, center_;
  };
  manager.addSensorModule(std::make_shared<PlaneSample>(manager.getTerrainEstimator(), normal, center));
  manager.setModeSchedule(ModeSchedule({0.5, 1.0}, {15, 11, 15}));  // RF swing
  manager.preSolverRun(0.0, 1.5, state);
  const auto& swing = *manager.getSwingTrajectoryPlanner();
  require(std::abs(swing.getZpositionConstraint(0, 0.75) - offset) < 1e-12,
      "Adaptive references used the previous sensor plane or world-Z offset");
  require(swing.getZpositionConstraint(2, 0.75) > offset,
      "Adaptive swing does not clear the sloped plane");
  const vector3_t tangent = normal.cross(vector3_t::UnitX()).normalized();
  for (const scalar_t gain : {0.0, 1.7}) {
    auto settings = model.modelSettings();
    settings.positionErrorGain = gain;
    AdaptivePlannerPreComputation precomputation(model.getPinocchioInterface(), model.getCentroidalModelInfo(),
        swing, *manager.getTerrainEstimator(), settings);
    for (const scalar_t time : {0.51, 0.75, 0.99}) {
      precomputation.request(Request::Constraint, time, state, input);
      const auto& config = precomputation.getEeNormalVelocityConstraintConfigs()[2];
      const scalar_t reference = swing.getZpositionConstraint(2, time);
      const scalar_t speed = swing.getZvelocityConstraint(2, time);
      for (const scalar_t displacement : {-0.7, 1.2}) {
        const vector3_t position = center + displacement * tangent + (reference - offset) * normal;
        const vector3_t velocity = 0.4 * tangent + speed * normal;
        scalar_t residual = config.b(0) + (config.Av * velocity)(0);
        if (config.Ax.size()) residual += (config.Ax * position)(0);
        require(std::abs(residual) < 1e-10,
            "Adaptive constraint mixes world Z with plane-normal position or velocity");
      }
    }
  }
}

void checkModel(wolf_planner::LeggedInterface& model, const std::string& task,
    const std::string& urdf, const std::string& reference) {
  model.setupOptimalControlProblem(task, urdf, reference, false);
  const auto& info = model.getCentroidalModelInfo();
  require(info.stateDim == 24 && info.inputDim == 24, "Wolf quadruped state/input contract changed");
  require(info.robotMass > 0.0, "Model mass must be positive");
  require(model.getGeometryInterface().getNumCollisionPairs() > 0, "Self-collision model was accidentally omitted");
  const auto state = model.getInitialState();
  wolf_planner::SafetyChecker guard(info);
  SystemObservation observation;
  observation.time = 0.0; observation.state = state;
  const vector_t zeroInput = vector_t::Zero(info.inputDim);
  require(guard.check(observation, state, zeroInput), "Nominal robot posture rejected");
  vector_t inverted = state; inverted(10) = std::acos(-1.0) / 2.0;
  require(!guard.check(observation, inverted, zeroInput), "Singular planned pitch accepted");
  inverted = state; inverted(11) = std::acos(-1.0);
  require(!guard.check(observation, inverted, zeroInput), "Inverted planned roll accepted");
  vector_t input = vector_t::Zero(info.inputDim);
  for (int leg = 0; leg < 4; ++leg) input[3 * leg + 2] = info.robotMass * 9.81 / 4.0;
  const auto& problem = model.getOptimalControlProblem();
  PreComputation precomputation;
  auto& dynamics = *problem.dynamicsPtr;
  const auto approximation = dynamics.linearApproximation(0.0, state, input, precomputation);
  require(approximation.f.allFinite() && approximation.dfdx.allFinite() && approximation.dfdu.allFinite(),
      "Robot dynamics or derivatives are not finite");
  // Verify generated derivatives against central differences of the actual
  // centroidal model. Independent perturbations cover state and contact input.
  constexpr double epsilon = 1e-6;
  for (Eigen::Index i = 0; i < state.size(); ++i) {
    vector_t plus = state, minus = state;
    plus[i] += epsilon; minus[i] -= epsilon;
    const vector_t finiteDifference = (dynamics.computeFlowMap(0.0, plus, input, precomputation) -
        dynamics.computeFlowMap(0.0, minus, input, precomputation)) / (2.0 * epsilon);
    require((finiteDifference - approximation.dfdx.col(i)).norm() < 1e-4 * (1.0 + finiteDifference.norm()),
        "Centroidal state Jacobian disagrees with finite differences");
  }
  for (Eigen::Index i = 0; i < input.size(); ++i) {
    vector_t plus = input, minus = input;
    plus[i] += epsilon; minus[i] -= epsilon;
    const vector_t finiteDifference = (dynamics.computeFlowMap(0.0, state, plus, precomputation) -
        dynamics.computeFlowMap(0.0, state, minus, precomputation)) / (2.0 * epsilon);
    require((finiteDifference - approximation.dfdu.col(i)).norm() < 1e-4 * (1.0 + finiteDifference.norm()),
        "Centroidal input Jacobian disagrees with finite differences");
  }
  auto manager = model.getLeggedReferenceManagerPtr();
  manager->setTargetTrajectories(TargetTrajectories({0.0, 0.2}, {state, state}, {input, input}));
  auto settings = model.sqpSettings();
  settings.threadPriority = 0;
  settings.printSolverStatistics = false;
  SqpSolver solver(settings, problem, model.getInitializer());
  solver.setReferenceManager(manager);
  solver.run(0.0, state, 0.2);
  const auto solution = solver.primalSolution(0.2);
  require(solution.timeTrajectory_.size() > 2, "Quadruped SQP returned no usable horizon");
  require(solution.timeTrajectory_.back() >= 0.2 - 1e-8, "Quadruped SQP truncated the horizon");
  for (const auto& x : solution.stateTrajectory_) require(x.size() == 24 && x.allFinite(), "Invalid quadruped state trajectory");
  for (const auto& u : solution.inputTrajectory_) require(u.size() == 24 && u.allFinite(), "Invalid quadruped input trajectory");
  require(solution.stateTrajectory_.front().isApprox(state, 1e-10), "Solver changed the initial measured state");
  require(std::isfinite(solver.getIterationsLog().back().cost), "Quadruped objective is non-finite");
  if (auto adaptive = std::dynamic_pointer_cast<ocs2::legged_robot::AdaptivePlannerReferenceManager>(manager)) {
    checkAdaptivePlane(model, *adaptive, state, input);
  }
}
}

int main(int argc, char** argv) {
  if (argc != 2) { std::cerr << "Usage: wolf_planner_model_test ROBOT_CONFIG_DIRECTORY\n"; return 2; }
  try {
    const std::filesystem::path config(argv[1]);
    const auto scratch = std::filesystem::temp_directory_path() / ("wolf_model_regression_" + std::to_string(getpid()));
    std::filesystem::create_directories(scratch);
    struct Cleanup { std::filesystem::path path; ~Cleanup() { std::error_code error; std::filesystem::remove_all(path, error); } } cleanup{scratch};
    auto taskText = readText(config / "task.info");
    taskText = std::regex_replace(taskText, std::regex("modelFolderCppAd[^\\r\\n]*"), "modelFolderCppAd " + scratch.string());
    taskText = std::regex_replace(taskText, std::regex("verboseCppAd[^\\r\\n]*"), "verboseCppAd false");
    const auto task = (scratch / "task.info").string();
    { std::ofstream output(task); output << taskText; }
    const auto urdf = (config / (config.filename().string() + ".urdf")).string();
    const auto reference = (config / "reference.info").string();
    wolf_planner::LeggedInterface standard(task, urdf, reference, false);
    checkModel(standard, task, urdf, reference);
    wolf_planner::AdaptivePlannerRobotInterface adaptive(task, urdf, reference, false);
    checkModel(adaptive, task, urdf, reference);
    wolf_planner::AdaptivePlannerRobotInterface hardAdaptive(task, urdf, reference, true);
    checkModel(hardAdaptive, task, urdf, reference);
    std::cout << "PASS: default/adaptive models, self-collision, dynamics Jacobians, real SQP horizon, synchronized sloped-plane constraints\n";
    return 0;
  } catch (const std::exception& error) { std::cerr << "FAIL: " << error.what() << '\n'; return 1; }
}

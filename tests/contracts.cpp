// SPDX-License-Identifier: BSD-3-Clause
#include <wolf_planner_interface/ContactMode.h>
#include <wolf_planner_interface/SwingTrajectoryPlanner.h>
#include <wolf_planner_adaptive/SensorValidation.h>
#include <wolf_planner_adaptive/StepReflex.h>
#include <wolf_planner_adaptive/TerrainEstimator.h>
#include <wolf_planner_adaptive/ContactForcesEstimator.h>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
template<class Function> void rejects(Function function) {
  bool rejected = false;
  try { function(); } catch (const std::logic_error&) { rejected = true; }
  require(rejected, "Malformed sample was accepted");
}
}
int main() {
  try {
    using namespace wolf_planner;
    using namespace ocs2::legged_robot;
    // Named OCS2 mode 10 means LF+LH, even though Wolf puts LH before RF.
    require(decodeContactMode(10) == std::array<bool,4>{true,true,false,false}, "Pace stance mapped to the wrong legs");
    require(decodeContactMode(4) == std::array<bool,4>{false,false,true,false}, "Right-front mode mapped to left-hind");
    rejects([] { decodeContactMode(16); });
    for (std::size_t mode = 0; mode < 16; ++mode)
      require(encodeContactMode(decodeContactMode(mode)) == mode, "Mode transport round-trip failed");

    SwingTrajectoryPlanner::Config config;
    config.swingHeight = 0.12;
    SwingTrajectoryPlanner swings(config, 4);
    swings.update(ocs2::ModeSchedule({0.5, 1.0}, {15, 11, 15}), 0.0);
    require(swings.getZpositionConstraint(2, 0.75) > 0.1, "Right-front swing did not lift");
    require(std::abs(swings.getZpositionConstraint(1, 0.75)) < 1e-12, "Left-hind stance incorrectly lifted");
    require(std::abs(swings.getZpositionConstraint(2, 0.5)) < 1e-12, "Swing lift-off is discontinuous");
    require(std::abs(swings.getZpositionConstraint(2, 1.0)) < 1e-12, "Swing touch-down is discontinuous");

    const std::vector<std::string> names{"lf","lh","rf","rh"};
    require(contactPermutation({"rf","rh","lf","lh","arm"}, names) == std::vector<std::size_t>{2,3,0,1}, "Contact sample order was not resolved by name");
    rejects([&] { contactPermutation({"lf","lh","rf","rf"}, names); });
    rejects([&] { contactPermutation({"lf","lh","rf"}, names); });

    TerrainEstimator terrain;
    require(std::abs(terrain.getTerrainHeightAt(3,4)) < 1e-12, "Startup terrain is not initialized flat");
    terrain.setTerrainNormal(Eigen::Vector3d(0,2,2));
    terrain.setTerrainCenter(Eigen::Vector3d(1,2,3));
    require(std::abs(terrain.getTerrainHeightAt(1,4)-1.0) < 1e-12, "Terrain plane height is wrong");
    rejects([&] { terrain.setTerrainNormal(Eigen::Vector3d::Zero()); });
    rejects([&] { terrain.setTerrainNormal(Eigen::Vector3d::UnitX()); });
    rejects([&] { terrain.setTerrainNormal(-Eigen::Vector3d::UnitZ()); });
    rejects([&] { terrain.setTerrainCenter(Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(),0,0)); });
    require(std::abs(terrain.getTerrainHeightAt(1,4)-1.0) < 1e-12, "Rejected terrain sample corrupted last valid plane");
    ocs2::vector_t basePose(6); basePose << 1,4,0,0.7,0,0;
    const auto aligned = terrain.alignBasePose(basePose, 0.4);
    const Eigen::Matrix3d rotation = (Eigen::AngleAxisd(aligned(3),Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(aligned(4),Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(aligned(5),Eigen::Vector3d::UnitX())).toRotationMatrix();
    require(rotation.col(2).isApprox(terrain.getTerrainNormal(),1e-12), "Base normal does not align with lateral terrain slope");
    require(std::abs(terrain.getTerrainNormal().dot(aligned.head<3>() - terrain.getTerrainCenter()) - 0.4) < 1e-12,
        "Base clearance is not measured at target XY along the terrain normal");
    rejects([&] { terrain.alignBasePose(basePose, 0.0); });
    for (int rate : {100, 200}) {
      StepReflex reflex;
      for (int i=0; i<=static_cast<int>(0.45*rate); ++i) {
        const double time=static_cast<double>(i)/rate;
        const bool impact=time<0.04 || (time>=0.25 && time<0.30);
        reflex.update(impact,time);
      }
      require(reflex.count()==2 && !reflex.active(), "Distinct impact count depends on solver update rate");
      reflex.update(false,0.9);
      require(reflex.count()==1, "Reflex failed to decay one step after half a second");
      reflex.update(false,1.4);
      require(reflex.count()==0, "Reflex failed to decay after the impact ended");
      reflex.update(true,1.5);
      reflex.update(false,0.0);
      require(reflex.count()==0 && !reflex.active(), "A previous MPC epoch leaked its reflex state");
    }
    const Eigen::Quaterniond yaw(Eigen::AngleAxisd(std::acos(-1.0)/2.0, Eigen::Vector3d::UnitZ()));
    require(rotateOdometryVelocity(yaw, Eigen::Vector3d::UnitX()).isApprox(Eigen::Vector3d::UnitY(),1e-12), "Odometry twist remained in child frame");
    rejects([] { rotateOdometryVelocity(Eigen::Quaterniond(0,0,0,0), Eigen::Vector3d::Zero()); });
    ContactForcesEstimator contacts;
    for (const auto& force : contacts.getContactForces()) require(force.isZero(), "Uninitialized contact force can trigger a reflex");
    std::cout << "PASS: named gait semantics, asymmetric swing, contact ordering, terrain validity, odometry frames, sensor initialization\n";
    return 0;
  } catch (const std::exception& error) { std::cerr << "FAIL: " << error.what() << '\n'; return 1; }
}

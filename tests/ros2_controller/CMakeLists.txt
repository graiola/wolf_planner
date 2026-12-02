cmake_minimum_required(VERSION 3.16)
project(wolf_planner_controller_validation LANGUAGES CXX)

# Explicit native integration gate; tests/ is deliberately ignored by colcon.
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
option(WOLF_GATE_CONTROLLER_ONLY "Build only the real controller/WBID receiver gate, without MPC" OFF)
if(NOT WOLF_GATE_CONTROLLER_ONLY)
  find_package(wolf_planner REQUIRED)
endif()
find_package(wolf_controller REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(wolf_msgs REQUIRED)
find_package(std_msgs REQUIRED)

if(NOT WOLF_GATE_CONTROLLER_ONLY)
  add_executable(wolf_planner_controller_smoke smoke.cpp)
  target_compile_features(wolf_planner_controller_smoke PRIVATE cxx_std_17)
  target_compile_definitions(wolf_planner_controller_smoke PRIVATE ROS2
    WOLF_PLANNER_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../.."
    WOLF_CONTROLLER_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures"
    WOLF_PLANNER_TEST_DIR="${CMAKE_CURRENT_BINARY_DIR}")
  target_link_libraries(wolf_planner_controller_smoke PRIVATE
    wolf_planner::wolf_planner Eigen3::Eigen)
  ament_target_dependencies(wolf_planner_controller_smoke PUBLIC
    wolf_controller rclcpp rclcpp_lifecycle wolf_msgs std_msgs)
endif()

# This independent build isolates the receiver and state machine from planner
# dependencies. The executable retains its original bootstrap target name.
if(WOLF_GATE_CONTROLLER_ONLY)
  add_executable(wolf_controller_bootstrap smoke.cpp)
else()
  add_executable(wolf_controller_bootstrap EXCLUDE_FROM_ALL smoke.cpp)
endif()
target_compile_features(wolf_controller_bootstrap PRIVATE cxx_std_17)
target_compile_definitions(wolf_controller_bootstrap PRIVATE ROS2 WOLF_GATE_CONTROLLER_ONLY
  WOLF_PLANNER_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../.."
  WOLF_CONTROLLER_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures")
target_link_libraries(wolf_controller_bootstrap PRIVATE Eigen3::Eigen)
ament_target_dependencies(wolf_controller_bootstrap PUBLIC
  wolf_controller rclcpp rclcpp_lifecycle wolf_msgs std_msgs)

enable_testing()
if(WOLF_GATE_CONTROLLER_ONLY)
  add_test(NAME wolf_controller_receiver COMMAND wolf_controller_bootstrap)
  # Eleven fresh controller instances each exercise stand-up, isolated loss and
  # a second stand-up/rearm. Keep the per-phase bounds inside the executable.
  set_tests_properties(wolf_controller_receiver PROPERTIES TIMEOUT 180)
else()
  add_test(NAME wolf_planner_controller_default COMMAND wolf_planner_controller_smoke default)
  add_test(NAME wolf_planner_controller_adaptive COMMAND wolf_planner_controller_smoke adaptive)
  set_tests_properties(wolf_planner_controller_default wolf_planner_controller_adaptive
    PROPERTIES TIMEOUT 240 RESOURCE_LOCK wolf_planner_controller_codegen)
endif()

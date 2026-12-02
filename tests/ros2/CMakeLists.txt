cmake_minimum_required(VERSION 3.16)
project(wolf_planner_ros2_validation LANGUAGES CXX)

# Optional native integration gate; the parent tests/ directory has COLCON_IGNORE.
find_package(ament_cmake REQUIRED)
find_package(wolf_planner REQUIRED)
find_package(rclcpp REQUIRED)
find_package(wolf_msgs REQUIRED)

add_executable(wolf_planner_ros2_smoke smoke.cpp)
target_compile_features(wolf_planner_ros2_smoke PRIVATE cxx_std_17)
target_link_libraries(wolf_planner_ros2_smoke PRIVATE wolf_planner::wolf_planner)
ament_target_dependencies(wolf_planner_ros2_smoke PUBLIC rclcpp wolf_msgs)
target_compile_definitions(wolf_planner_ros2_smoke PRIVATE
  WOLF_PLANNER_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../.."
  WOLF_PLANNER_TEST_DIR="${CMAKE_CURRENT_BINARY_DIR}")

enable_testing()
add_executable(wolf_planner_command_gait command_interface.cpp)
target_compile_features(wolf_planner_command_gait PRIVATE cxx_std_17)
target_link_libraries(wolf_planner_command_gait PRIVATE wolf_planner::wolf_planner)
ament_target_dependencies(wolf_planner_command_gait PUBLIC rclcpp)
target_compile_definitions(wolf_planner_command_gait PRIVATE
  WOLF_PLANNER_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../..")
add_test(NAME wolf_planner_command_gait COMMAND wolf_planner_command_gait)
set_tests_properties(wolf_planner_command_gait PROPERTIES TIMEOUT 20)
add_test(NAME wolf_planner_ros2_smoke_default COMMAND wolf_planner_ros2_smoke default)
add_test(NAME wolf_planner_ros2_smoke_adaptive COMMAND wolf_planner_ros2_smoke adaptive)
set_tests_properties(wolf_planner_ros2_smoke_default wolf_planner_ros2_smoke_adaptive
  PROPERTIES TIMEOUT 240 RESOURCE_LOCK wolf_planner_ros2_codegen)

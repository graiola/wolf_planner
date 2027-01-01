cmake_minimum_required(VERSION 3.16)
project(wolf_planner_interface VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(wolf_planner_mpc REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/constraint/EndEffectorLinearConstraint.cpp
  src/constraint/FrictionConeConstraint.cpp
  src/constraint/ZeroForceConstraint.cpp
  src/constraint/NormalVelocityConstraintCppAd.cpp
  src/constraint/ZeroVelocityConstraintCppAd.cpp
  src/initialization/LeggedRobotInitializer.cpp
  src/PlannerInterface.cpp
  src/SwingTrajectoryPlanner.cpp
  src/LeggedReferenceManager.cpp
  src/LeggedRobotPreComputation.cpp
  src/LeggedInterface.cpp
  src/SpotKinovaModel.cpp
  src/ros2/CommandInterface.cpp
  src/visualization/PlannerVisualization.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC wolf_planner_mpc::mpc)
ament_target_dependencies(${PROJECT_NAME} PUBLIC rclcpp geometry_msgs std_msgs nav_msgs visualization_msgs tf2_ros tf2_geometry_msgs)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp geometry_msgs std_msgs nav_msgs visualization_msgs tf2_ros tf2_geometry_msgs wolf_planner_mpc)
ament_package()

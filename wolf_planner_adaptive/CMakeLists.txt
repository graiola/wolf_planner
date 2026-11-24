cmake_minimum_required(VERSION 3.16)
project(wolf_planner_adaptive VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(wolf_msgs REQUIRED)
find_package(wolf_planner_interface REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/constraint/AdaptiveFrictionConeConstraint.cpp
  src/synchronized_module/TerrainEstimationReceiver.cpp
  src/synchronized_module/ContactForcesReceiver.cpp
  src/synchronized_module/OdomReceiver.cpp
  src/AdaptivePlanner.cpp
  src/TerrainEstimator.cpp
  src/ContactForcesEstimator.cpp
  src/OdomEstimator.cpp
  src/AdaptivePlannerReferenceManager.cpp
  src/AdaptivePlannerRobotInterface.cpp
  src/AdaptivePlannerPreComputation.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC wolf_planner_interface::wolf_planner_interface)
ament_target_dependencies(${PROJECT_NAME} PUBLIC rclcpp pluginlib nav_msgs wolf_msgs wolf_planner_interface)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
pluginlib_export_plugin_description_file(wolf_planner_interface ${PROJECT_NAME}_plugins.xml)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp pluginlib nav_msgs wolf_msgs wolf_planner_interface)
ament_package()

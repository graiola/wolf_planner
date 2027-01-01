cmake_minimum_required(VERSION 3.16)
project(wolf_planner VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(wolf_msgs REQUIRED)
find_package(wolf_planner_interface REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/WolfPlannerRos.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC wolf_planner_interface::wolf_planner_interface)
ament_target_dependencies(${PROJECT_NAME} PUBLIC rclcpp pluginlib geometry_msgs std_srvs wolf_msgs wolf_planner_interface)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

add_executable(wolf_planner_node src/WolfPlannerNode.cpp)
target_link_libraries(wolf_planner_node PRIVATE ${PROJECT_NAME})
install(TARGETS wolf_planner_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
ament_python_install_package(wolf_planner_launch)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp pluginlib geometry_msgs std_srvs wolf_msgs wolf_planner_interface)
ament_package()

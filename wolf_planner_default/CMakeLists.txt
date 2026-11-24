cmake_minimum_required(VERSION 3.16)
project(wolf_planner_default VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(wolf_planner_interface REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/DefaultPlanner.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC wolf_planner_interface::wolf_planner_interface)
ament_target_dependencies(${PROJECT_NAME} PUBLIC rclcpp pluginlib wolf_planner_interface)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
pluginlib_export_plugin_description_file(wolf_planner_interface ${PROJECT_NAME}_plugins.xml)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp pluginlib wolf_planner_interface)
ament_package()

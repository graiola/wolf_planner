cmake_minimum_required(VERSION 3.16)
project(wolf_mpc_environment_probe LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
set(WOLF_PLANNER_MPC_NUMERICAL_PREFIX "" CACHE PATH "Numerical prefix under test")
list(PREPEND CMAKE_PREFIX_PATH "${WOLF_PLANNER_MPC_NUMERICAL_PREFIX}")
find_package(pinocchio REQUIRED)
find_package(hpp-fcl REQUIRED)

include("${CMAKE_CURRENT_SOURCE_DIR}/../../../wolf_planner_mpc/cmake/numerical_environment.cmake")
wolf_planner_mpc_numerical_environment_hooks(
  "${WOLF_PLANNER_MPC_NUMERICAL_PREFIX}" numerical_environment_hooks)
ament_environment_hooks(${numerical_environment_hooks})

# Resolve by SONAME at runtime. Linking the numerical imported targets here
# would add a build RPATH and hide a missing environment hook.
add_executable(numerical_runtime_probe runtime_probe.c)
target_link_libraries(numerical_runtime_probe PRIVATE ${CMAKE_DL_LIBS})
set_target_properties(numerical_runtime_probe PROPERTIES SKIP_BUILD_RPATH TRUE INSTALL_RPATH "")
install(TARGETS numerical_runtime_probe DESTINATION lib/${PROJECT_NAME})
file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/numerical-libraries.txt"
  CONTENT "$<TARGET_FILE:pinocchio::pinocchio>\n$<TARGET_FILE:hpp-fcl::hpp-fcl>\n")
ament_package()

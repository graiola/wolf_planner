cmake_minimum_required(VERSION 3.16)
project(wolf_planner_contracts LANGUAGES CXX)
find_package(wolf_planner_mpc REQUIRED)
if(NOT TARGET wolf_planner_mpc::robotics)
  message(FATAL_ERROR "Build/install wolf_planner_mpc with WOLF_PLANNER_MPC_BUILD_ROBOTICS=ON first")
endif()
enable_testing()
set(WOLF_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")
set(WOLF_PLANNER_TEST_SPOT_KINOVA_URDF "" CACHE FILEPATH "Expanded physical Spot+Kinova URDF")
if(WOLF_PLANNER_TEST_SPOT_KINOVA_URDF)
  add_executable(wolf_planner_spot_kinova_model_test
    spot_kinova_model.cpp
    ${WOLF_ROOT}/wolf_planner_interface/src/SpotKinovaModel.cpp)
  target_include_directories(wolf_planner_spot_kinova_model_test PRIVATE ${WOLF_ROOT}/wolf_planner_interface/include)
  target_link_libraries(wolf_planner_spot_kinova_model_test PRIVATE wolf_planner_mpc::robotics)
  add_test(NAME wolf_planner_spot_kinova_model
    COMMAND wolf_planner_spot_kinova_model_test "${WOLF_PLANNER_TEST_SPOT_KINOVA_URDF}")
endif()
add_executable(wolf_planner_model_cache_test model_cache.cpp)
target_include_directories(wolf_planner_model_cache_test PRIVATE ${WOLF_ROOT}/wolf_planner_interface/include)
target_link_libraries(wolf_planner_model_cache_test PRIVATE wolf_planner_mpc::mpc)
add_test(NAME wolf_planner_model_cache COMMAND wolf_planner_model_cache_test)
add_executable(wolf_planner_contract_test
  contracts.cpp
  ${WOLF_ROOT}/wolf_planner_interface/src/SwingTrajectoryPlanner.cpp
  ${WOLF_ROOT}/wolf_planner_adaptive/src/TerrainEstimator.cpp
  ${WOLF_ROOT}/wolf_planner_adaptive/src/ContactForcesEstimator.cpp)
target_include_directories(wolf_planner_contract_test PRIVATE
  ${WOLF_ROOT}/wolf_planner_interface/include ${WOLF_ROOT}/wolf_planner_adaptive/include)
target_link_libraries(wolf_planner_contract_test PRIVATE wolf_planner_mpc::mpc)
add_test(NAME wolf_planner_contracts COMMAND wolf_planner_contract_test)

option(WOLF_PLANNER_TEST_MODEL "Build and exercise the actual Wolf quadruped model and MPC" ON)
if(WOLF_PLANNER_TEST_MODEL)
  add_executable(wolf_planner_model_test
    model.cpp
    ${WOLF_ROOT}/wolf_planner_interface/src/constraint/EndEffectorLinearConstraint.cpp
    ${WOLF_ROOT}/wolf_planner_interface/src/constraint/FrictionConeConstraint.cpp
    ${WOLF_ROOT}/wolf_planner_interface/src/constraint/ZeroForceConstraint.cpp
    ${WOLF_ROOT}/wolf_planner_interface/src/constraint/NormalVelocityConstraintCppAd.cpp
    ${WOLF_ROOT}/wolf_planner_interface/src/constraint/ZeroVelocityConstraintCppAd.cpp
    ${WOLF_ROOT}/wolf_planner_interface/src/initialization/LeggedRobotInitializer.cpp
    ${WOLF_ROOT}/wolf_planner_interface/src/SwingTrajectoryPlanner.cpp
    ${WOLF_ROOT}/wolf_planner_interface/src/LeggedReferenceManager.cpp
    ${WOLF_ROOT}/wolf_planner_interface/src/LeggedRobotPreComputation.cpp
    ${WOLF_ROOT}/wolf_planner_interface/src/LeggedInterface.cpp
    ${WOLF_ROOT}/wolf_planner_interface/src/SpotKinovaModel.cpp
    ${WOLF_ROOT}/wolf_planner_adaptive/src/TerrainEstimator.cpp
    ${WOLF_ROOT}/wolf_planner_adaptive/src/ContactForcesEstimator.cpp
    ${WOLF_ROOT}/wolf_planner_adaptive/src/OdomEstimator.cpp
    ${WOLF_ROOT}/wolf_planner_adaptive/src/AdaptivePlannerReferenceManager.cpp
    ${WOLF_ROOT}/wolf_planner_adaptive/src/AdaptivePlannerRobotInterface.cpp
    ${WOLF_ROOT}/wolf_planner_adaptive/src/AdaptivePlannerPreComputation.cpp
    ${WOLF_ROOT}/wolf_planner_adaptive/src/constraint/AdaptiveFrictionConeConstraint.cpp)
  target_include_directories(wolf_planner_model_test PRIVATE
    ${WOLF_ROOT}/wolf_planner_interface/include ${WOLF_ROOT}/wolf_planner_adaptive/include)
  target_link_libraries(wolf_planner_model_test PRIVATE wolf_planner_mpc::mpc)
  add_test(NAME wolf_planner_model COMMAND wolf_planner_model_test
    ${WOLF_ROOT}/wolf_planner/config/robots/spot)
  add_test(NAME wolf_planner_configuration COMMAND wolf_planner_model_test
    --configuration ${WOLF_ROOT}/wolf_planner/config/robots)
  set_tests_properties(wolf_planner_model PROPERTIES TIMEOUT 300)
  set_tests_properties(wolf_planner_configuration PROPERTIES TIMEOUT 30)
  if(WOLF_PLANNER_TEST_SPOT_KINOVA_URDF)
    set(coupled_config "${CMAKE_CURRENT_BINARY_DIR}/spot_kinova")
    foreach(settings task reference gait)
      configure_file("${WOLF_ROOT}/wolf_planner/config/robots/spot_kinova/${settings}.info"
                     "${coupled_config}/${settings}.info" COPYONLY)
    endforeach()
    configure_file("${WOLF_PLANNER_TEST_SPOT_KINOVA_URDF}" "${coupled_config}/spot_kinova.urdf" COPYONLY)
    add_test(NAME wolf_planner_spot_kinova_sqp COMMAND wolf_planner_model_test "${coupled_config}")
    set_tests_properties(wolf_planner_spot_kinova_sqp PROPERTIES TIMEOUT 450)
  endif()
endif()

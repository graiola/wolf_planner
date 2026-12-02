cmake_minimum_required(VERSION 3.16)
project(wolf_planner_mpc VERSION 0.1.0 LANGUAGES C CXX)

# The numerical library is deliberately independent of ROS. This mode is useful
# for deterministic regression tests and non-ROS users of the retained solver.
option(WOLF_PLANNER_MPC_STANDALONE "Build without ament/ROS" OFF)
option(WOLF_PLANNER_MPC_BUILD_ROBOTICS "Build the centroidal/Pinocchio robot model" ON)
option(WOLF_PLANNER_MPC_FETCH_QP_DEPS "Download pinned HPIPM and BLASFEO if absent" OFF)
option(WOLF_PLANNER_MPC_BUILD_TESTS "Build numerical regression tests" ${BUILD_TESTING})
set(WOLF_PLANNER_MPC_NUMERICAL_PREFIX "" CACHE PATH
  "Coherent Pinocchio/HPP-FCL installation exported by the ROS environment")
if(WOLF_PLANNER_MPC_NUMERICAL_PREFIX)
  list(PREPEND CMAKE_PREFIX_PATH "${WOLF_PLANNER_MPC_NUMERICAL_PREFIX}")
endif()
set(WOLF_PLANNER_MPC_CODEGEN_C_COMPILER "${CMAKE_C_COMPILER}" CACHE FILEPATH
  "Absolute C compiler path available at runtime for generated model libraries")
if(NOT IS_ABSOLUTE "${WOLF_PLANNER_MPC_CODEGEN_C_COMPILER}" OR
   NOT EXISTS "${WOLF_PLANNER_MPC_CODEGEN_C_COMPILER}")
  message(FATAL_ERROR "WOLF_PLANNER_MPC_CODEGEN_C_COMPILER must name an existing absolute compiler path")
endif()

if(NOT WOLF_PLANNER_MPC_STANDALONE)
  find_package(ament_cmake REQUIRED)
endif()
# Eigen 5 keeps the Eigen3 CMake package name but its version file rejects a
# major-3 request. Check the lower bound explicitly, without excluding newer APIs.
find_package(Eigen3 REQUIRED NO_MODULE)
if(Eigen3_VERSION VERSION_LESS 3.3)
  message(FATAL_ERROR "wolf_planner_mpc requires Eigen >= 3.3")
endif()
find_package(Boost REQUIRED COMPONENTS filesystem)
find_package(Threads REQUIRED)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(cmake/qp_dependencies.cmake)

set(OCS2_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/ocs2")
include(cmake/sources.cmake)

add_library(wolf_planner_mpc_solver SHARED ${WOLF_PLANNER_MPC_SOLVER_SOURCES})
set_property(SOURCE "${OCS2_ROOT}/ocs2_core/src/automatic_differentation/CppAdInterface.cpp"
  APPEND PROPERTY COMPILE_DEFINITIONS
  WOLF_PLANNER_MPC_CODEGEN_C_COMPILER="${WOLF_PLANNER_MPC_CODEGEN_C_COMPILER}")
add_library(wolf_planner_mpc::solver ALIAS wolf_planner_mpc_solver)
set_target_properties(wolf_planner_mpc_solver PROPERTIES EXPORT_NAME solver INSTALL_RPATH "$ORIGIN")
target_compile_features(wolf_planner_mpc_solver PUBLIC cxx_std_17)
target_link_libraries(wolf_planner_mpc_solver PUBLIC
  Eigen3::Eigen Boost::filesystem Threads::Threads
  wolf_planner_mpc_hpipm wolf_planner_mpc_blasfeo
  ${CMAKE_DL_LIBS})
foreach(include_dir IN LISTS WOLF_PLANNER_MPC_SOLVER_INCLUDE_DIRS)
  target_include_directories(wolf_planner_mpc_solver PUBLIC "$<BUILD_INTERFACE:${include_dir}>")
endforeach()
target_include_directories(wolf_planner_mpc_solver SYSTEM PUBLIC
  "$<BUILD_INTERFACE:${OCS2_ROOT}/ocs2_thirdparty/include>"
  "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")

add_library(wolf_planner_mpc INTERFACE)
add_library(wolf_planner_mpc::mpc ALIAS wolf_planner_mpc)
set_target_properties(wolf_planner_mpc PROPERTIES EXPORT_NAME mpc)
target_link_libraries(wolf_planner_mpc INTERFACE wolf_planner_mpc_solver)
set(export_targets wolf_planner_mpc wolf_planner_mpc_solver)

if(WOLF_PLANNER_MPC_BUILD_ROBOTICS)
  find_package(pinocchio REQUIRED)
  find_package(hpp-fcl REQUIRED)
  add_library(wolf_planner_mpc_robotics SHARED ${WOLF_PLANNER_MPC_ROBOTICS_SOURCES})
  add_library(wolf_planner_mpc::robotics ALIAS wolf_planner_mpc_robotics)
  set_target_properties(wolf_planner_mpc_robotics PROPERTIES EXPORT_NAME robotics INSTALL_RPATH "$ORIGIN")
  target_compile_features(wolf_planner_mpc_robotics PUBLIC cxx_std_17)
  # Pinocchio exports enlarged MPL list/vector limits. Disable Boost's default
  # preprocessed (20-item) headers consistently even in configuration-only TUs.
  target_compile_definitions(wolf_planner_mpc_robotics PUBLIC BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS)
  target_link_libraries(wolf_planner_mpc_robotics PUBLIC
    wolf_planner_mpc_solver pinocchio::pinocchio hpp-fcl::hpp-fcl)
  foreach(include_dir IN LISTS WOLF_PLANNER_MPC_ROBOTICS_INCLUDE_DIRS)
    target_include_directories(wolf_planner_mpc_robotics PUBLIC "$<BUILD_INTERFACE:${include_dir}>")
  endforeach()
  target_include_directories(wolf_planner_mpc_robotics PUBLIC
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
  target_link_libraries(wolf_planner_mpc INTERFACE wolf_planner_mpc_robotics)
  # Generated model libraries are ABI-sensitive. Export a toolchain identity so
  # consumers cannot accidentally reuse a cache from another numerical build.
  file(SHA256 "${OCS2_ROOT}/upstream_manifest.json" vendor_digest)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${OCS2_ROOT}/upstream_manifest.json")
  string(TOUPPER "${CMAKE_BUILD_TYPE}" cache_build_type)
  string(SHA256 model_cache_abi
    "${vendor_digest};${CMAKE_CXX_COMPILER_ID};${CMAKE_CXX_COMPILER_VERSION};${CMAKE_C_COMPILER_ID};${CMAKE_C_COMPILER_VERSION};${WOLF_PLANNER_MPC_CODEGEN_C_COMPILER};${CMAKE_SYSTEM_PROCESSOR};${CMAKE_CXX_FLAGS};${CMAKE_CXX_FLAGS_${cache_build_type}};${Eigen3_VERSION};${Boost_VERSION};${pinocchio_VERSION};${hpp-fcl_VERSION};${urdfdom_VERSION};${urdfdom_headers_VERSION};${WOLF_PLANNER_MPC_BLASFEO_TARGET}")
  target_compile_definitions(wolf_planner_mpc INTERFACE
    WOLF_PLANNER_MPC_CACHE_ABI="${model_cache_abi}")
  list(APPEND export_targets wolf_planner_mpc_robotics)
endif()

install(TARGETS ${export_targets} EXPORT wolf_planner_mpcTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
if(WOLF_PLANNER_MPC_STANDALONE)
  install(EXPORT wolf_planner_mpcTargets FILE wolf_planner_mpcTargets.cmake
    NAMESPACE wolf_planner_mpc:: DESTINATION share/${PROJECT_NAME}/cmake)
endif()
foreach(include_dir IN LISTS WOLF_PLANNER_MPC_SOLVER_INCLUDE_DIRS)
  install(DIRECTORY "${include_dir}/" DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
endforeach()
if(WOLF_PLANNER_MPC_BUILD_ROBOTICS)
  foreach(include_dir IN LISTS WOLF_PLANNER_MPC_ROBOTICS_INCLUDE_DIRS)
    install(DIRECTORY "${include_dir}/" DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
  endforeach()
endif()
install(DIRECTORY "${OCS2_ROOT}/ocs2_thirdparty/include/" DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES "${OCS2_ROOT}/LICENCE.txt" "${OCS2_ROOT}/upstream_manifest.json"
  "${OCS2_ROOT}/README.md" DESTINATION share/${PROJECT_NAME}/third_party/ocs2)
install(DIRECTORY licenses/ DESTINATION share/${PROJECT_NAME}/licenses)
install(DIRECTORY patches/ DESTINATION share/${PROJECT_NAME}/patches)
install(FILES cmake/installed_qp_dependencies.cmake DESTINATION share/${PROJECT_NAME}/cmake)

if(WOLF_PLANNER_MPC_BUILD_TESTS)
  enable_testing()
  add_executable(wolf_planner_mpc_numerical_test test/numerical_regression.cpp)
  target_link_libraries(wolf_planner_mpc_numerical_test PRIVATE wolf_planner_mpc_solver)
  add_test(NAME wolf_planner_mpc_numerical COMMAND wolf_planner_mpc_numerical_test)
  set_tests_properties(wolf_planner_mpc_numerical PROPERTIES TIMEOUT 60)
  if(WOLF_PLANNER_MPC_BUILD_ROBOTICS)
    set(WOLF_PLANNER_MPC_TEST_ROBOT_DIR
      "${CMAKE_CURRENT_SOURCE_DIR}/../wolf_planner/config/robots/go1"
      CACHE PATH "Directory containing the checked-in Go1 URDF/task/reference fixtures")
    add_executable(wolf_planner_mpc_robotics_test test/robotics_regression.cpp)
    target_link_libraries(wolf_planner_mpc_robotics_test PRIVATE wolf_planner_mpc_robotics)
    add_test(NAME wolf_planner_mpc_robotics COMMAND wolf_planner_mpc_robotics_test
      "${WOLF_PLANNER_MPC_TEST_ROBOT_DIR}/go1.urdf"
      "${WOLF_PLANNER_MPC_TEST_ROBOT_DIR}/task.info"
      "${WOLF_PLANNER_MPC_TEST_ROBOT_DIR}/reference.info")
    set_tests_properties(wolf_planner_mpc_robotics PROPERTIES TIMEOUT 300)
  endif()
endif()

if(WOLF_PLANNER_MPC_STANDALONE)
  configure_package_config_file(cmake/wolf_planner_mpcConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/wolf_planner_mpcConfig.cmake"
    INSTALL_DESTINATION share/${PROJECT_NAME}/cmake)
  write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/wolf_planner_mpcConfigVersion.cmake"
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/wolf_planner_mpcConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/wolf_planner_mpcConfigVersion.cmake"
    DESTINATION share/${PROJECT_NAME}/cmake)
else()
  ament_export_dependencies(Eigen3 Boost Threads)
  if(WOLF_PLANNER_MPC_BUILD_ROBOTICS)
    ament_export_dependencies(pinocchio hpp-fcl)
  endif()
  if(WOLF_PLANNER_MPC_NUMERICAL_PREFIX)
    include(cmake/numerical_environment.cmake)
    wolf_planner_mpc_numerical_environment_hooks(
      "${WOLF_PLANNER_MPC_NUMERICAL_PREFIX}" numerical_environment_hooks)
    ament_environment_hooks(${numerical_environment_hooks})
  endif()
  # Register both imported targets and the runtime library-path environment
  # hook; isolated colcon installs must be discoverable after sourcing setup.
  ament_export_targets(wolf_planner_mpcTargets HAS_LIBRARY_TARGET)
  ament_package(CONFIG_EXTRAS cmake/wolf_planner_mpc-extras.cmake.in)
endif()

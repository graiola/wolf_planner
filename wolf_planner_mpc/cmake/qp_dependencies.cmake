# The QP backend is mathematically essential. Prefer already installed libraries;
# downloading sources requires the explicit WOLF_PLANNER_MPC_FETCH_QP_DEPS opt-in.
include("${CMAKE_CURRENT_LIST_DIR}/installed_qp_dependencies.cmake")
if(TARGET wolf_planner_mpc_hpipm AND TARGET wolf_planner_mpc_blasfeo)
  return()
endif()
if(NOT WOLF_PLANNER_MPC_FETCH_QP_DEPS)
  message(FATAL_ERROR
    "Install HPIPM and BLASFEO, or explicitly configure -DWOLF_PLANNER_MPC_FETCH_QP_DEPS=ON. "
    "See wolf_planner_mpc/README.md for pinned revisions.")
endif()

include(FetchContent)
# GENERIC is portable; select an architecture explicitly for deployment
# benchmarks. Never infer the deployment target from the build machine.
set(WOLF_PLANNER_MPC_BLASFEO_TARGET GENERIC CACHE STRING "BLASFEO deployment architecture")
set(TARGET "${WOLF_PLANNER_MPC_BLASFEO_TARGET}" CACHE STRING "BLASFEO target" FORCE)
set(BUILD_SHARED_LIBS ON CACHE BOOL "Build numerical dependencies as shared libraries")
set(BLASFEO_EXAMPLES OFF CACHE BOOL "Disable BLASFEO demos" FORCE)
set(HPIPM_TESTING OFF CACHE BOOL "Disable HPIPM demos" FORCE)
FetchContent_Declare(wolf_blasfeo
  GIT_REPOSITORY https://github.com/giaf/blasfeo.git
  GIT_TAG ae6e2d1dea015862a09990b95905038a756ffc7d
  GIT_SHALLOW FALSE)
FetchContent_MakeAvailable(wolf_blasfeo)
set(BLASFEO_PATH "${wolf_blasfeo_SOURCE_DIR}" CACHE PATH "Pinned BLASFEO source" FORCE)
set(BLASFEO_INCLUDE_DIR "${wolf_blasfeo_SOURCE_DIR}/include" CACHE PATH "BLASFEO headers" FORCE)
set(BLASFEO_LIB_DIR "${wolf_blasfeo_BINARY_DIR}" CACHE PATH "BLASFEO build" FORCE)
FetchContent_Declare(wolf_hpipm
  GIT_REPOSITORY https://github.com/giaf/hpipm.git
  GIT_TAG 255ffdf38d3a5e2c3285b29568ce65ae286e5faf
  GIT_SHALLOW FALSE)
FetchContent_MakeAvailable(wolf_hpipm)
set_target_properties(blasfeo hpipm PROPERTIES INSTALL_RPATH "$ORIGIN")
# Imported façade targets ensure our install export refers to discoverable
# external libraries, without exporting either upstream project's build tree.
add_library(wolf_planner_mpc_blasfeo INTERFACE IMPORTED)
set_target_properties(wolf_planner_mpc_blasfeo PROPERTIES
  INTERFACE_LINK_LIBRARIES blasfeo
  INTERFACE_INCLUDE_DIRECTORIES "${wolf_blasfeo_SOURCE_DIR}/include")
add_library(wolf_planner_mpc_hpipm INTERFACE IMPORTED)
set_target_properties(wolf_planner_mpc_hpipm PROPERTIES
  INTERFACE_LINK_LIBRARIES "hpipm;wolf_planner_mpc_blasfeo"
  INTERFACE_INCLUDE_DIRECTORIES "${wolf_hpipm_SOURCE_DIR}/include")

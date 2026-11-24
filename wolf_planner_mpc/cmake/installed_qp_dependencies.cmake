# Called by the installed package config. Paths are discovered at consumption
# time, so exported targets never embed the original developer's checkout.
find_path(WOLF_PLANNER_MPC_HPIPM_INCLUDE_DIR NAMES hpipm_d_ocp_qp.h
  PATH_SUFFIXES include include/hpipm hpipm)
find_library(WOLF_PLANNER_MPC_HPIPM_LIBRARY NAMES hpipm)
find_path(WOLF_PLANNER_MPC_BLASFEO_INCLUDE_DIR NAMES blasfeo_common.h
  PATH_SUFFIXES include include/blasfeo blasfeo)
find_library(WOLF_PLANNER_MPC_BLASFEO_LIBRARY NAMES blasfeo)
if(NOT WOLF_PLANNER_MPC_HPIPM_INCLUDE_DIR OR NOT WOLF_PLANNER_MPC_HPIPM_LIBRARY
   OR NOT WOLF_PLANNER_MPC_BLASFEO_INCLUDE_DIR OR NOT WOLF_PLANNER_MPC_BLASFEO_LIBRARY)
  set(wolf_planner_mpc_FOUND FALSE)
  set(wolf_planner_mpc_NOT_FOUND_MESSAGE
    "HPIPM and BLASFEO headers/libraries are required. Add their prefix to CMAKE_PREFIX_PATH.")
  return()
endif()
if(NOT TARGET wolf_planner_mpc_blasfeo)
  add_library(wolf_planner_mpc_blasfeo UNKNOWN IMPORTED)
  set_target_properties(wolf_planner_mpc_blasfeo PROPERTIES
    IMPORTED_LOCATION "${WOLF_PLANNER_MPC_BLASFEO_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${WOLF_PLANNER_MPC_BLASFEO_INCLUDE_DIR}")
endif()
if(NOT TARGET wolf_planner_mpc_hpipm)
  add_library(wolf_planner_mpc_hpipm UNKNOWN IMPORTED)
  set_target_properties(wolf_planner_mpc_hpipm PROPERTIES
    IMPORTED_LOCATION "${WOLF_PLANNER_MPC_HPIPM_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${WOLF_PLANNER_MPC_HPIPM_INCLUDE_DIR}"
    INTERFACE_LINK_LIBRARIES wolf_planner_mpc_blasfeo)
endif()

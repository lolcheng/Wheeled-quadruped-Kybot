#----------------------------------------------------------------
# Generated CMake target import file for configuration "Release".
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "rl_quadruped_controller::rl_quadruped_controller" for configuration "Release"
set_property(TARGET rl_quadruped_controller::rl_quadruped_controller APPEND PROPERTY IMPORTED_CONFIGURATIONS RELEASE)
set_target_properties(rl_quadruped_controller::rl_quadruped_controller PROPERTIES
  IMPORTED_LOCATION_RELEASE "${_IMPORT_PREFIX}/lib/rl_quadruped_controller/librl_quadruped_controller.so"
  IMPORTED_SONAME_RELEASE "librl_quadruped_controller.so"
  )

list(APPEND _cmake_import_check_targets rl_quadruped_controller::rl_quadruped_controller )
list(APPEND _cmake_import_check_files_for_rl_quadruped_controller::rl_quadruped_controller "${_IMPORT_PREFIX}/lib/rl_quadruped_controller/librl_quadruped_controller.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)

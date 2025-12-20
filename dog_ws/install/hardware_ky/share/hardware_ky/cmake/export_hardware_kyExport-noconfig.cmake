#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "hardware_ky::hardware_ky" for configuration ""
set_property(TARGET hardware_ky::hardware_ky APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(hardware_ky::hardware_ky PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libhardware_ky.so"
  IMPORTED_SONAME_NOCONFIG "libhardware_ky.so"
  )

list(APPEND _cmake_import_check_targets hardware_ky::hardware_ky )
list(APPEND _cmake_import_check_files_for_hardware_ky::hardware_ky "${_IMPORT_PREFIX}/lib/libhardware_ky.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)

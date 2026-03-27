# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_embodied_robot_simulation_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED embodied_robot_simulation_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(embodied_robot_simulation_FOUND FALSE)
  elseif(NOT embodied_robot_simulation_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(embodied_robot_simulation_FOUND FALSE)
  endif()
  return()
endif()
set(_embodied_robot_simulation_CONFIG_INCLUDED TRUE)

# output package information
if(NOT embodied_robot_simulation_FIND_QUIETLY)
  message(STATUS "Found embodied_robot_simulation: 0.0.1 (${embodied_robot_simulation_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'embodied_robot_simulation' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${embodied_robot_simulation_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(embodied_robot_simulation_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${embodied_robot_simulation_DIR}/${_extra}")
endforeach()

# Install script for directory: /home/smz/桌面/robot/R550ForX3-src(foxy)20231218/wheeltec_robot_gazebo

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/home/smz/桌面/robot/install/wheeltec_robot_gazebo")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Install shared libraries without execute permission?
if(NOT DEFINED CMAKE_INSTALL_SO_NO_EXE)
  set(CMAKE_INSTALL_SO_NO_EXE "1")
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "FALSE")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/wheeltec_robot_gazebo" TYPE DIRECTORY FILES
    "/home/smz/桌面/robot/R550ForX3-src(foxy)20231218/wheeltec_robot_gazebo/launch"
    "/home/smz/桌面/robot/R550ForX3-src(foxy)20231218/wheeltec_robot_gazebo/worlds"
    "/home/smz/桌面/robot/R550ForX3-src(foxy)20231218/wheeltec_robot_gazebo/urdf"
    "/home/smz/桌面/robot/R550ForX3-src(foxy)20231218/wheeltec_robot_gazebo/config"
    )
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/wheeltec_robot_gazebo" TYPE PROGRAM FILES
    "/home/smz/桌面/robot/R550ForX3-src(foxy)20231218/wheeltec_robot_gazebo/src/filter_system_mock.py"
    "/home/smz/桌面/robot/R550ForX3-src(foxy)20231218/wheeltec_robot_gazebo/src/align_controller.py"
    "/home/smz/桌面/robot/R550ForX3-src(foxy)20231218/wheeltec_robot_gazebo/src/leveling_vision_controller.py"
    "/home/smz/桌面/robot/R550ForX3-src(foxy)20231218/wheeltec_robot_gazebo/src/hopper_load_simulator.py"
    "/home/smz/桌面/robot/R550ForX3-src(foxy)20231218/wheeltec_robot_gazebo/src/malt_task_state_machine.py"
    "/home/smz/桌面/robot/R550ForX3-src(foxy)20231218/wheeltec_robot_gazebo/src/manual_keydrive.py"
    "/home/smz/桌面/robot/R550ForX3-src(foxy)20231218/wheeltec_robot_gazebo/src/malt_interfaces.py"
    )
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ament_index/resource_index/package_run_dependencies" TYPE FILE FILES "/home/smz/桌面/robot/build/wheeltec_robot_gazebo/ament_cmake_index/share/ament_index/resource_index/package_run_dependencies/wheeltec_robot_gazebo")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ament_index/resource_index/parent_prefix_path" TYPE FILE FILES "/home/smz/桌面/robot/build/wheeltec_robot_gazebo/ament_cmake_index/share/ament_index/resource_index/parent_prefix_path/wheeltec_robot_gazebo")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/wheeltec_robot_gazebo/environment" TYPE FILE FILES "/opt/ros/foxy/share/ament_cmake_core/cmake/environment_hooks/environment/ament_prefix_path.sh")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/wheeltec_robot_gazebo/environment" TYPE FILE FILES "/home/smz/桌面/robot/build/wheeltec_robot_gazebo/ament_cmake_environment_hooks/ament_prefix_path.dsv")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/wheeltec_robot_gazebo/environment" TYPE FILE FILES "/opt/ros/foxy/share/ament_cmake_core/cmake/environment_hooks/environment/path.sh")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/wheeltec_robot_gazebo/environment" TYPE FILE FILES "/home/smz/桌面/robot/build/wheeltec_robot_gazebo/ament_cmake_environment_hooks/path.dsv")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/wheeltec_robot_gazebo" TYPE FILE FILES "/home/smz/桌面/robot/build/wheeltec_robot_gazebo/ament_cmake_environment_hooks/local_setup.bash")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/wheeltec_robot_gazebo" TYPE FILE FILES "/home/smz/桌面/robot/build/wheeltec_robot_gazebo/ament_cmake_environment_hooks/local_setup.sh")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/wheeltec_robot_gazebo" TYPE FILE FILES "/home/smz/桌面/robot/build/wheeltec_robot_gazebo/ament_cmake_environment_hooks/local_setup.zsh")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/wheeltec_robot_gazebo" TYPE FILE FILES "/home/smz/桌面/robot/build/wheeltec_robot_gazebo/ament_cmake_environment_hooks/local_setup.dsv")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/wheeltec_robot_gazebo" TYPE FILE FILES "/home/smz/桌面/robot/build/wheeltec_robot_gazebo/ament_cmake_environment_hooks/package.dsv")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ament_index/resource_index/packages" TYPE FILE FILES "/home/smz/桌面/robot/build/wheeltec_robot_gazebo/ament_cmake_index/share/ament_index/resource_index/packages/wheeltec_robot_gazebo")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/wheeltec_robot_gazebo/cmake" TYPE FILE FILES
    "/home/smz/桌面/robot/build/wheeltec_robot_gazebo/ament_cmake_core/wheeltec_robot_gazeboConfig.cmake"
    "/home/smz/桌面/robot/build/wheeltec_robot_gazebo/ament_cmake_core/wheeltec_robot_gazeboConfig-version.cmake"
    )
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/wheeltec_robot_gazebo" TYPE FILE FILES "/home/smz/桌面/robot/R550ForX3-src(foxy)20231218/wheeltec_robot_gazebo/package.xml")
endif()

if(CMAKE_INSTALL_COMPONENT)
  set(CMAKE_INSTALL_MANIFEST "install_manifest_${CMAKE_INSTALL_COMPONENT}.txt")
else()
  set(CMAKE_INSTALL_MANIFEST "install_manifest.txt")
endif()

string(REPLACE ";" "\n" CMAKE_INSTALL_MANIFEST_CONTENT
       "${CMAKE_INSTALL_MANIFEST_FILES}")
file(WRITE "/home/smz/桌面/robot/build/wheeltec_robot_gazebo/${CMAKE_INSTALL_MANIFEST}"
     "${CMAKE_INSTALL_MANIFEST_CONTENT}")

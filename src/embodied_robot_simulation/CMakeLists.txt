cmake_minimum_required(VERSION 3.5)
project(embodied_robot_simulation)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(gazebo_ros REQUIRED)

install(FILES
  launch/simulation.launch.py
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY
  launch
  models
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  robot_controller.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
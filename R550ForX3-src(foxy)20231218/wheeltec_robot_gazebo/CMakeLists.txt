cmake_minimum_required(VERSION 3.5)
project(wheeltec_robot_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds urdf config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  src/filter_system_mock.py
  src/align_controller.py
  src/leveling_vision_controller.py
  src/hopper_load_simulator.py
  src/malt_task_state_machine.py
  src/manual_keydrive.py
  src/malt_interfaces.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

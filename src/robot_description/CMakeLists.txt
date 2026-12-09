cmake_minimum_required(VERSION 3.8)
project(robot_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(xacro REQUIRED)

install(
  DIRECTORY
    urdf
    launch
    meshes
    rviz
    config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/keyboard_direct.py
    scripts/web_dashboard.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES
    scripts/map_manager.py
    scripts/agv_control_manager.py
    scripts/amcl_helper.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
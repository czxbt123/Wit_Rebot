cmake_minimum_required(VERSION 3.8)
project(wit_moveit_humble_compat)

if(EXISTS "/usr/bin/python3")
  set(Python3_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH
      "Python matching the ROS Humble installation" FORCE)
endif()

find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/move_group_humble_safe
  DESTINATION lib/${PROJECT_NAME})

ament_package()

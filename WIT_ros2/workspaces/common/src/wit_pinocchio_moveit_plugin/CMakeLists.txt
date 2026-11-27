cmake_minimum_required(VERSION 3.8)
project(wit_pinocchio_moveit_plugin)

# ROS Humble's apt Pinocchio/eigenpy was built for Ubuntu's Python.  A user
# may launch colcon from Conda (including a newer Python without NumPy), so
# select the matching system interpreter before ament discovers Python.
if(EXISTS "/usr/bin/python3")
  set(Python3_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH
      "Python matching the ROS Humble installation" FORCE)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(pinocchio REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

# The numerical implementation remains in WIT_pinocchio.  This ROS package
# compiles that canonical source directly because the monorepo CMake target is
# intentionally not installed into the ROS workspace.
get_filename_component(WIT_REPOSITORY_ROOT
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../" ABSOLUTE)

add_library(${PROJECT_NAME} SHARED
  src/wit_pinocchio_kinematics_plugin.cpp
  ${WIT_REPOSITORY_ROOT}/WIT_pinocchio/src/pinocchio_kinematics_model.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PRIVATE
  include
  ${WIT_REPOSITORY_ROOT}/WIT_pinocchio/include
  ${WIT_REPOSITORY_ROOT}/WIT_control/include)
ament_target_dependencies(${PROJECT_NAME}
  geometry_msgs
  moveit_core
  moveit_msgs
  pluginlib
  rclcpp)
target_link_libraries(${PROJECT_NAME} pinocchio::pinocchio)

pluginlib_export_plugin_description_file(
  moveit_core wit_pinocchio_moveit_plugin.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(FILES wit_pinocchio_moveit_plugin.xml
  DESTINATION share/${PROJECT_NAME})

ament_package()

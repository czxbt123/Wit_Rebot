cmake_minimum_required(VERSION 3.22)
project(wit_rebot_ht_moveit_commander)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Freetype REQUIRED)
find_package(LibXml2 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# Demo 源码由 commissioning 维护，ROS 包仍提供原来的 ros2 run 目标。
get_filename_component(DEMO_SOURCE_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../WIT_commissioning/demos/Wit_Rebot_HT/src"
  ABSOLUTE)

add_executable(11_run_cartesian_sine_trajectory "${DEMO_SOURCE_DIR}/10_Wit_rebot_cartesian_sine.cpp")
target_link_libraries(11_run_cartesian_sine_trajectory PRIVATE ${rclcpp_TARGETS} ${moveit_ros_planning_interface_TARGETS})

get_filename_component(TASKS_DIR "${DEMO_SOURCE_DIR}/../../../../WIT_tasks" ABSOLUTE)
add_library(wit_drawing_geometry STATIC "${TASKS_DIR}/drawing/shapes.cpp")
target_include_directories(wit_drawing_geometry PUBLIC "${TASKS_DIR}")
target_link_libraries(wit_drawing_geometry PUBLIC Eigen3::Eigen PRIVATE Freetype::Freetype LibXml2::LibXml2)

add_library(wit_rebot_ht_shape_drawing STATIC
  "${DEMO_SOURCE_DIR}/shape_drawing.cpp")
target_include_directories(wit_rebot_ht_shape_drawing PUBLIC
  $<BUILD_INTERFACE:${DEMO_SOURCE_DIR}>)
ament_target_dependencies(wit_rebot_ht_shape_drawing
  rclcpp
  controller_manager_msgs
  moveit_ros_planning_interface
  sensor_msgs
  std_msgs
  visualization_msgs)
target_link_libraries(wit_rebot_ht_shape_drawing wit_drawing_geometry)

add_executable(14_run_draw_heart "${DEMO_SOURCE_DIR}/12_Wit_rebot_draw_heart.cpp")
add_executable(15_run_draw_text "${DEMO_SOURCE_DIR}/13_Wit_rebot_draw_text.cpp")
foreach(shape_target IN ITEMS 14_run_draw_heart 15_run_draw_text)
  target_link_libraries(${shape_target} PRIVATE wit_rebot_ht_shape_drawing)
endforeach()

install(TARGETS
  11_run_cartesian_sine_trajectory
  14_run_draw_heart
  15_run_draw_text
  DESTINATION lib/${PROJECT_NAME})

install(FILES "${DEMO_SOURCE_DIR}/../README.md"
  DESTINATION share/${PROJECT_NAME}/examples)

if(BUILD_TESTING)
  foreach(test IN ITEMS canvas shapes timing)
    add_executable(test_drawing_${test} "${TASKS_DIR}/drawing/tests/test_${test}.cpp")
    target_link_libraries(test_drawing_${test} PRIVATE wit_drawing_geometry)
    add_test(NAME drawing_${test} COMMAND test_drawing_${test})
  endforeach()
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

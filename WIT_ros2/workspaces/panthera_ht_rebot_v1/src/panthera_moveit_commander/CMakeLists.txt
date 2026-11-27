cmake_minimum_required(VERSION 3.22)
project(panthera_moveit_commander)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Freetype REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(panthera_interfaces REQUIRED)
find_package(control_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(11_run_cartesian_sine_trajectory examples/11_run_cartesian_sine_trajectory.cpp)
target_link_libraries(11_run_cartesian_sine_trajectory PRIVATE ${rclcpp_TARGETS} ${moveit_ros_planning_interface_TARGETS})

add_executable(13_run_draw_circle examples/13_run_draw_circle.cpp)
target_link_libraries(13_run_draw_circle PRIVATE ${rclcpp_TARGETS} ${moveit_ros_planning_interface_TARGETS} ${example_interfaces_TARGETS})

add_executable(16_run_pick_red_cube examples/16_run_pick_red_cube.cpp)
target_link_libraries(16_run_pick_red_cube PRIVATE
  ${rclcpp_TARGETS}
  ${rclcpp_action_TARGETS}
  ${moveit_ros_planning_interface_TARGETS}
  ${control_msgs_TARGETS}
  ${trajectory_msgs_TARGETS})

add_library(panthera_shape_drawing STATIC
  examples/shape_drawing.cpp)
target_include_directories(panthera_shape_drawing PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/examples>)
ament_target_dependencies(panthera_shape_drawing
  rclcpp
  moveit_ros_planning_interface
  std_msgs
  visualization_msgs)
target_link_libraries(panthera_shape_drawing Freetype::Freetype)

foreach(shape_target IN ITEMS 14_run_draw_heart 15_run_draw_text)
  add_executable(${shape_target} examples/${shape_target}.cpp)
  target_link_libraries(${shape_target} PRIVATE panthera_shape_drawing)
endforeach()

add_library(panthera_example_support STATIC
  examples/example_support.cpp)
target_include_directories(panthera_example_support PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/examples>)
ament_target_dependencies(panthera_example_support
  rclcpp
  rclcpp_action
  moveit_ros_planning_interface
  control_msgs
  sensor_msgs
  trajectory_msgs)

set(PANTHERA_CONTROL_EXAMPLES
  01_status_monitor
  02_status_forward_kinematics
  03_status_record_joint_trajectory
  04_run_move_home
  05_run_inverse_kinematics
  06_run_joint_position_velocity
  07_run_synchronized_joint_arrival
  08_run_cartesian_position_velocity
  09_run_quintic_zero_velocity_interpolation
  10_run_joint_sine_trajectory
  12_run_gravity_friction_impedance_observer
  17_run_replay_joint_trajectory)

foreach(example_target IN LISTS PANTHERA_CONTROL_EXAMPLES)
  add_executable(${example_target}
    examples/${example_target}.cpp)
  target_link_libraries(${example_target} PRIVATE panthera_example_support)
endforeach()

set(PANTHERA_COMMANDER_TARGETS
  11_run_cartesian_sine_trajectory
  13_run_draw_circle
  14_run_draw_heart
  15_run_draw_text
  16_run_pick_red_cube
  ${PANTHERA_CONTROL_EXAMPLES}
)
install(TARGETS ${PANTHERA_COMMANDER_TARGETS}
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  docs
  DESTINATION share/${PROJECT_NAME}
)
install(FILES examples/README.md
  DESTINATION share/${PROJECT_NAME}/examples)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

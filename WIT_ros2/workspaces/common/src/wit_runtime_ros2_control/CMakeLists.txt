cmake_minimum_required(VERSION 3.8)
project(wit_runtime_ros2_control)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(jsoncpp CONFIG REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(${PROJECT_NAME} SHARED src/system.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} PUBLIC
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle)
target_link_libraries(${PROJECT_NAME} PRIVATE JsonCpp::JsonCpp)

if(BUILD_TESTING)
  add_executable(test_runtime_identity test/test_runtime_identity.cpp)
  target_compile_features(test_runtime_identity PRIVATE cxx_std_17)
  target_link_libraries(test_runtime_identity PRIVATE JsonCpp::JsonCpp)
  add_test(NAME runtime_identity COMMAND test_runtime_identity)
endif()

pluginlib_export_plugin_description_file(
  hardware_interface wit_runtime_ros2_control.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/guarded_simulator
  scripts/simulator_state_publisher
  scripts/wait_for_simulator
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/witd_joint_state_publisher.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME witd_joint_state_publisher)
install(FILES wit_runtime_ros2_control.xml DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()

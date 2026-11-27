cmake_minimum_required(VERSION 3.8)
project(wit_description_ros)

find_package(ament_cmake REQUIRED)

get_filename_component(
  WIT_DESCRIPTION_ROOT
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../WIT_description"
  ABSOLUTE
)
if(NOT EXISTS "${WIT_DESCRIPTION_ROOT}/urdf/ReBot_Arm_DM.urdf")
  message(FATAL_ERROR "Canonical WIT_description is missing: ${WIT_DESCRIPTION_ROOT}")
endif()

install(
  DIRECTORY
    "${WIT_DESCRIPTION_ROOT}/urdf"
    "${WIT_DESCRIPTION_ROOT}/meshes"
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

cmake_minimum_required(VERSION 3.16)
project(wit_rebot LANGUAGES CXX)

option(WIT_BUILD_TESTS "Build offline C++ tests" ON)
option(WIT_BUILD_RUNTIME "Build the hardware-owner runtime skeleton" ON)
option(WIT_WITH_PINOCCHIO "Build the C++ Pinocchio model adapter" OFF)
option(
  WIT_WITH_HIGH_TORQUE
  "Build the optional official HighTorque/Panthera motor SDK adapter"
  OFF
)

# Point this at Panthera-HT_SDK/panthera_cpp/motor_cpp to build the official
# SDK together with WIT.  Leave it empty to use an already installed
# hightorque_robot CMake package.
set(
  WIT_HIGH_TORQUE_SDK_SOURCE_DIR ""
  CACHE PATH "Path to the official HighTorque motor_cpp SDK source"
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(WIT_BUILD_TESTS)
  enable_testing()
endif()

add_subdirectory(WIT_core)
add_subdirectory(WIT_control)
add_subdirectory(WIT_pinocchio)
if(WIT_BUILD_RUNTIME)
  add_subdirectory(WIT_runtime)
  add_subdirectory(WIT_commissioning)
endif()

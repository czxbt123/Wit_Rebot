add_library(wit_core_cpp
  src_cpp/backend_factory.cpp
  src_cpp/compact_motion_client.cpp
  src_cpp/dm_motor_client.cpp
  src_cpp/private_can.cpp
  src_cpp/compact_motion.cpp
  src_cpp/motor_client.cpp
  src_cpp/wit_usb2can_serial.cpp
)
add_library(WIT::core ALIAS wit_core_cpp)

target_include_directories(wit_core_cpp
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_features(wit_core_cpp PUBLIC cxx_std_17)
target_compile_options(wit_core_cpp PRIVATE -Wall -Wextra -Wpedantic)

if(WIT_BUILD_TESTS)
  add_executable(wit_core_cpp_test tests_cpp/test_core.cpp)
  target_link_libraries(wit_core_cpp_test PRIVATE WIT::core)
  add_test(NAME wit_core_cpp_test COMMAND wit_core_cpp_test)
endif()


add_library(wit_core
  src/backend/backend_factory.cpp
  src/backend/compact_motion_client.cpp
  src/protocol/compact_motion.cpp
  src/transport/dm_usb2can_serial.cpp
  src/vendors/dm/motor_client.cpp
  src/vendors/wit/motor_client.cpp
  src/vendors/wit/private_protocol.cpp
)
add_library(WIT::core ALIAS wit_core)

target_include_directories(wit_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_features(wit_core PUBLIC cxx_std_17)
target_compile_options(wit_core PRIVATE -Wall -Wextra -Wpedantic)

if(WIT_BUILD_TESTS)
  add_executable(wit_core_test tests/cpp/test_core.cpp)
  target_link_libraries(wit_core_test PRIVATE WIT::core)
  add_test(NAME wit_core_test COMMAND wit_core_test)
endif()


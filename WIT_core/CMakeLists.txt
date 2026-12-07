add_library(wit_core
  src/backend/backend_factory.cpp
  src/backend/compact_motion_client.cpp
  src/backend/mujoco_motor_client.cpp
  src/backend/shadow_motor_backend.cpp
  src/protocol/compact_motion.cpp
  src/transport/dm_usb2can_serial.cpp
  src/vendors/dm/motor_client.cpp
)
add_library(WIT::core ALIAS wit_core)

target_include_directories(wit_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_features(wit_core PUBLIC cxx_std_17)
target_compile_options(wit_core PRIVATE -Wall -Wextra -Wpedantic)

if(WIT_WITH_HIGH_TORQUE)
  if(WIT_HIGH_TORQUE_SDK_SOURCE_DIR)
    if(NOT EXISTS "${WIT_HIGH_TORQUE_SDK_SOURCE_DIR}/CMakeLists.txt")
      message(FATAL_ERROR
        "WIT_HIGH_TORQUE_SDK_SOURCE_DIR must point to "
        "Panthera-HT_SDK/panthera_cpp/motor_cpp"
      )
    endif()
    add_subdirectory(
      "${WIT_HIGH_TORQUE_SDK_SOURCE_DIR}"
      "${CMAKE_BINARY_DIR}/third_party/high_torque_sdk"
      EXCLUDE_FROM_ALL
    )
    set(WIT_HIGH_TORQUE_SDK_TARGET hightorque_motor)

    # The upstream SDK locates libserialport.so but does not export the
    # directory containing libserialport.h. This matters for consumers of its
    # public robot.hpp header and for non-system dependency prefixes.
    if(SERIALPORT_LIBRARY)
      get_filename_component(
        WIT_SERIALPORT_LIBRARY_DIR "${SERIALPORT_LIBRARY}" DIRECTORY
      )
      get_filename_component(
        WIT_SERIALPORT_USR_DIR "${WIT_SERIALPORT_LIBRARY_DIR}/../.." ABSOLUTE
      )
    endif()
    find_path(
      WIT_SERIALPORT_INCLUDE_DIR
      NAMES libserialport.h
      HINTS "${WIT_SERIALPORT_USR_DIR}/include"
    )
    if(NOT WIT_SERIALPORT_INCLUDE_DIR)
      message(FATAL_ERROR
        "libserialport.h not found; install libserialport-dev or provide "
        "a matching dependency prefix"
      )
    endif()
    target_include_directories(
      hightorque_motor PUBLIC "${WIT_SERIALPORT_INCLUDE_DIR}"
    )
  else()
    find_package(hightorque_robot CONFIG REQUIRED)
    set(WIT_HIGH_TORQUE_SDK_TARGET hightorque_robot::hightorque_robot)
  endif()

  target_sources(wit_core PRIVATE
    src/vendors/high_torque/motor_client.cpp
  )
  target_link_libraries(wit_core PRIVATE ${WIT_HIGH_TORQUE_SDK_TARGET})
  target_compile_definitions(wit_core PUBLIC WIT_WITH_HIGH_TORQUE=1)
endif()

if(WIT_BUILD_TESTS)
  add_executable(wit_core_test tests/cpp/test_core.cpp)
  target_link_libraries(wit_core_test PRIVATE WIT::core)
  add_test(NAME wit_core_test COMMAND wit_core_test)
endif()


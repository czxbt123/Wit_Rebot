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
target_compile_options(wit_core PRIVATE
  $<$<CXX_COMPILER_ID:MSVC>:/W4>
  $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall;-Wextra;-Wpedantic>
)

if(WIT_WITH_HIGH_TORQUE)
  if(WIT_HIGH_TORQUE_SDK_SOURCE_DIR)
    if(NOT EXISTS "${WIT_HIGH_TORQUE_SDK_SOURCE_DIR}/CMakeLists.txt")
      message(FATAL_ERROR
        "WIT_HIGH_TORQUE_SDK_SOURCE_DIR must point to "
        "Panthera-HT_SDK/panthera_cpp/motor_cpp"
      )
    endif()
    # WIT owns the user-facing tools and tests.  Do not also build the
    # vendor's examples when the SDK is embedded, especially on Windows where
    # that would substantially enlarge the desktop build.
    set(HIGHTORQUE_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(HIGHTORQUE_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    add_subdirectory(
      "${WIT_HIGH_TORQUE_SDK_SOURCE_DIR}"
      "${CMAKE_BINARY_DIR}/third_party/high_torque_sdk"
      EXCLUDE_FROM_ALL
    )
    set(WIT_HIGH_TORQUE_SDK_TARGET hightorque_motor)
    # The bundled SDK only prints its private version string at startup.
    # Extract it from the selected SDK rather than pinning a displayed value.
    set(_ht_header "${WIT_HIGH_TORQUE_SDK_SOURCE_DIR}/include/hardware/robot.hpp")
    if(EXISTS "${_ht_header}")
      set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_ht_header}")
      file(STRINGS "${_ht_header}" _ht_version_line REGEX "SDK_version2[ \t]*=")
      string(REGEX MATCH "[0-9]+[.][0-9]+[.][0-9]+" _ht_version "${_ht_version_line}")
    endif()

    if(NOT WIN32)
      # The Ubuntu SDK locates libserialport.so but does not export the
      # directory containing libserialport.h.  The Windows SDK instead ships
      # its own Win32 serial implementation and must not require this header.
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
    endif()
  else()
    find_package(hightorque_robot CONFIG REQUIRED)
    set(WIT_HIGH_TORQUE_SDK_TARGET hightorque_robot::hightorque_robot)
    set(_ht_version "${hightorque_robot_VERSION}")
  endif()

  target_sources(wit_core PRIVATE
    src/vendors/high_torque/motor_client.cpp
  )
  target_link_libraries(wit_core PRIVATE ${WIT_HIGH_TORQUE_SDK_TARGET})
  target_compile_definitions(wit_core PUBLIC WIT_WITH_HIGH_TORQUE=1)
  if(_ht_version)
    target_compile_definitions(wit_core PRIVATE WIT_HT_SDK_VERSION="${_ht_version}")
  endif()
endif()

if(WIT_BUILD_TESTS)
  add_executable(wit_core_test tests/cpp/test_core.cpp)
  target_compile_options(wit_core_test PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/UNDEBUG>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-UNDEBUG>)
  target_link_libraries(wit_core_test PRIVATE WIT::core)
  add_test(NAME wit_core_test COMMAND wit_core_test)
endif()


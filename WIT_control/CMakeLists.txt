find_package(ruckig 0.9 CONFIG REQUIRED)

add_library(wit_control
  src/adaptation/payload_estimator.cpp
  src/commissioning/mit_autotune.cpp
  src/dynamics/friction_compensation.cpp
  src/gravity/gravity_feedforward.cpp
  src/gravity/gravity_closed_loop.cpp
  src/impedance/joint_impedance.cpp
  src/kinematics/cartesian_endpoint_trim.cpp
  src/position/posvel_gravity_feedforward.cpp
  src/transition/cartesian_linear.cpp
  src/transition/minimum_jerk.cpp
  src/transition/jerk_limited.cpp
)
add_library(WIT::control ALIAS wit_control)

target_include_directories(wit_control
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_features(wit_control PUBLIC cxx_std_17)
target_compile_options(wit_control PRIVATE
  $<$<CXX_COMPILER_ID:MSVC>:/W4>
  $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall;-Wextra;-Wpedantic>
)
# Ruckig is an implementation detail of jerk_limited.cpp. Keeping the target
# private prevents /opt/ros headers from leaking into Pinocchio/URDF consumers,
# which use the cmeel toolchain and must not mix URDF ABI variants.
target_link_libraries(wit_control PRIVATE ruckig::ruckig)

if(WIT_BUILD_TESTS)
  add_executable(wit_control_test tests/test_gravity.cpp)
  target_link_libraries(wit_control_test PRIVATE WIT::control)
  add_test(NAME wit_control_test COMMAND wit_control_test)

  add_executable(
    wit_cartesian_endpoint_trim_test
    tests/test_cartesian_endpoint_trim.cpp
  )
  target_link_libraries(wit_cartesian_endpoint_trim_test PRIVATE WIT::control)
  add_test(
    NAME wit_cartesian_endpoint_trim_test
    COMMAND wit_cartesian_endpoint_trim_test
  )

  add_executable(
    wit_jerk_limited_test
    tests/test_jerk_limited.cpp
  )
  target_link_libraries(wit_jerk_limited_test PRIVATE WIT::control)
  add_test(NAME wit_jerk_limited_test COMMAND wit_jerk_limited_test)

  add_executable(
    wit_cartesian_linear_test
    tests/test_cartesian_linear.cpp
  )
  target_link_libraries(wit_cartesian_linear_test PRIVATE WIT::control)
  add_test(NAME wit_cartesian_linear_test COMMAND wit_cartesian_linear_test)

  add_executable(
    wit_payload_estimator_test
    tests/test_payload_estimator.cpp
  )
  target_link_libraries(wit_payload_estimator_test PRIVATE WIT::control)
  add_test(NAME wit_payload_estimator_test COMMAND wit_payload_estimator_test)
  # Release builds also run the checks and calls inside assert expressions.
  foreach(target IN ITEMS wit_control_test wit_cartesian_endpoint_trim_test
          wit_jerk_limited_test wit_cartesian_linear_test wit_payload_estimator_test)
    target_compile_options(${target} PRIVATE
      $<$<CXX_COMPILER_ID:MSVC>:/UNDEBUG>
      $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-UNDEBUG>)
  endforeach()
endif()

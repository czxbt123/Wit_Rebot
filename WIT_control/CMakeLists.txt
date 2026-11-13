add_library(wit_control_cpp
  src_cpp/gravity/pd_gravity_controller.cpp
  src_cpp/gravity/gravity_feedforward.cpp
  src_cpp/gravity/gravity_closed_loop.cpp
  src_cpp/transition/minimum_jerk.cpp
)
add_library(WIT::control ALIAS wit_control_cpp)

target_include_directories(wit_control_cpp
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_features(wit_control_cpp PUBLIC cxx_std_17)
target_compile_options(wit_control_cpp PRIVATE -Wall -Wextra -Wpedantic)

add_executable(wit_replay_compare tools_cpp/replay_compare.cpp)
target_link_libraries(wit_replay_compare PRIVATE WIT::control)

if(WIT_BUILD_TESTS)
  add_executable(wit_control_cpp_test tests_cpp/test_pd_gravity.cpp)
  target_link_libraries(wit_control_cpp_test PRIVATE WIT::control)
  add_test(NAME wit_control_cpp_test COMMAND wit_control_cpp_test)
endif()

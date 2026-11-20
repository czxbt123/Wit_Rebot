find_package(Threads REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(WIT_ROBOT_PROFILE
  "${CMAKE_SOURCE_DIR}/configs/robots/wit_rebot_v1.yaml"
)
set(WIT_GRAVITY_PROFILE
  "${CMAKE_SOURCE_DIR}/configs/controllers/gravity.yaml"
)
set(WIT_MIT_PROFILE
  "${CMAKE_SOURCE_DIR}/configs/controllers/mit.yaml"
)
set(WIT_POSVEL_PROFILE
  "${CMAKE_SOURCE_DIR}/configs/controllers/posvel.yaml"
)
set(WIT_CALIBRATION_PROFILE
  "${CMAKE_SOURCE_DIR}/configs/calibrations/development_arm.yaml"
)
set(WIT_SAFETY_PROFILE
  "${CMAKE_SOURCE_DIR}/configs/controllers/safety.yaml"
)
set(WIT_DEPLOYMENT_PROFILE
  "${CMAKE_SOURCE_DIR}/configs/deployments/development_linux.yaml"
)
set(WIT_GENERATED_PROFILE_CPP
  "${CMAKE_CURRENT_BINARY_DIR}/generated/wit_profile.cpp"
)
add_custom_command(
  OUTPUT "${WIT_GENERATED_PROFILE_CPP}"
  COMMAND "${Python3_EXECUTABLE}"
          "${CMAKE_CURRENT_SOURCE_DIR}/cmake/generate_wit_profile.py"
          --robot "${WIT_ROBOT_PROFILE}"
          --calibration "${WIT_CALIBRATION_PROFILE}"
          --gravity "${WIT_GRAVITY_PROFILE}"
          --mit "${WIT_MIT_PROFILE}"
          --posvel "${WIT_POSVEL_PROFILE}"
          --safety "${WIT_SAFETY_PROFILE}"
          --deployment "${WIT_DEPLOYMENT_PROFILE}"
          --output "${WIT_GENERATED_PROFILE_CPP}"
  DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/generate_wit_profile.py"
    "${WIT_ROBOT_PROFILE}"
    "${WIT_CALIBRATION_PROFILE}"
    "${WIT_GRAVITY_PROFILE}"
    "${WIT_MIT_PROFILE}"
    "${WIT_POSVEL_PROFILE}"
    "${WIT_SAFETY_PROFILE}"
    "${WIT_DEPLOYMENT_PROFILE}"
  VERBATIM
)

add_library(wit_runtime
  src/controlled_exit.cpp
  src/local_rpc.cpp
  src/periodic_loop.cpp
  src/runtime.cpp
  src/witd_service.cpp
  "${WIT_GENERATED_PROFILE_CPP}"
)
add_library(WIT::runtime ALIAS wit_runtime)

target_include_directories(wit_runtime
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_features(wit_runtime PUBLIC cxx_std_17)
target_compile_options(wit_runtime PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(wit_runtime PUBLIC WIT::core WIT::control Threads::Threads)
if(WIN32)
  target_link_libraries(wit_runtime PUBLIC ws2_32)
endif()

add_executable(witd src/witd_main.cpp)
target_link_libraries(witd PRIVATE WIT::runtime)
if(WIT_WITH_PINOCCHIO)
  target_link_libraries(witd PRIVATE WIT::pinocchio)
endif()

target_compile_definitions(witd PRIVATE
  WIT_DEFAULT_URDF_PATH="${CMAKE_SOURCE_DIR}/WIT_description/urdf/ReBot_Arm_WIT.urdf"
)

if(WIT_BUILD_TESTS)
  add_executable(wit_runtime_test tests/cpp/test_runtime.cpp)
  target_link_libraries(wit_runtime_test PRIVATE WIT::runtime)
  add_test(NAME wit_runtime_test COMMAND wit_runtime_test)
  if(WIT_WITH_PINOCCHIO)
    add_test(
      NAME witd_fk_preview_test
      COMMAND witd --fk-preview --joints 0,-0.5,-1,0,0,0
    )
  endif()
endif()

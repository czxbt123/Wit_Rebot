find_package(Threads REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(WIT_ACTIVE_CONFIG "${CMAKE_SOURCE_DIR}/configs/active.yaml" CACHE FILEPATH "Active product selector")
set(profile_resolver "${CMAKE_CURRENT_SOURCE_DIR}/cmake/active_profile.py")
execute_process(
  COMMAND "${Python3_EXECUTABLE}" "${profile_resolver}" "${CMAKE_SOURCE_DIR}" "${WIT_ACTIVE_CONFIG}"
  RESULT_VARIABLE profile_status OUTPUT_VARIABLE profile_paths OUTPUT_STRIP_TRAILING_WHITESPACE
)
if(NOT profile_status EQUAL 0)
  message(FATAL_ERROR "Cannot resolve active product from ${WIT_ACTIVE_CONFIG}")
endif()
string(REPLACE "\n" ";" profile_paths "${profile_paths}")
set(profile_manifest "")
foreach(entry IN LISTS profile_paths)
  string(REGEX MATCH "^[A-Z_]+" key "${entry}")
  string(REGEX REPLACE "^[A-Z_]+=" "" selected "${entry}")
  if(WIN32 AND key STREQUAL "WIT_DEPLOYMENT_PROFILE" AND DEFINED WIT_DEPLOYMENT_PROFILE)
    # Windows installer selects the platform-specific transport explicitly.
    set(selected "${WIT_DEPLOYMENT_PROFILE}")
  endif()
  if(DEFINED ${key} AND NOT "${${key}}" STREQUAL "${selected}")
    message(FATAL_ERROR "Stale ${key} differs from ${WIT_ACTIVE_CONFIG}. Use a fresh build directory and -DWIT_ACTIVE_CONFIG for alternate products.")
  endif()
  set(${key} "${selected}")
  file(SHA256 "${selected}" digest)
  string(APPEND profile_manifest "${key}=${selected} ${digest}\n")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${selected}")
endforeach()
message(STATUS "WIT product: ${WIT_ROBOT_PROFILE}, model: ${WIT_DEFAULT_URDF_PATH}")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${WIT_ACTIVE_CONFIG}" "${profile_resolver}" "${WIT_ROBOT_PROFILE}")
set(profile_inputs "${CMAKE_CURRENT_BINARY_DIR}/generated/active_paths.txt")
file(GENERATE OUTPUT "${profile_inputs}" CONTENT "${profile_manifest}")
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
    "${profile_inputs}"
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
target_compile_options(wit_runtime PRIVATE
  $<$<CXX_COMPILER_ID:MSVC>:/W4>
  $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall;-Wextra;-Wpedantic>
)
target_link_libraries(wit_runtime PUBLIC WIT::core WIT::control Threads::Threads)
if(WIN32)
  target_link_libraries(wit_runtime PUBLIC ws2_32)
endif()

add_executable(witd src/witd_main.cpp)
# A configure-only run must never certify the previous executable. Force a
# relink even when a changed input produces the same generated C++ values.
string(SHA256 profile_digest "${profile_manifest}")
target_compile_definitions(witd PRIVATE WIT_PROFILE_DIGEST="${profile_digest}")
add_custom_command(TARGET witd POST_BUILD
  COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${profile_inputs}"
          "${CMAKE_CURRENT_BINARY_DIR}/active_paths.txt"
  VERBATIM
)
target_link_libraries(witd PRIVATE WIT::runtime)
if(WIT_WITH_PINOCCHIO)
  target_link_libraries(witd PRIVATE WIT::pinocchio)
endif()

target_compile_definitions(witd PRIVATE
  WIT_DEFAULT_URDF_PATH="${WIT_DEFAULT_URDF_PATH}"
)

if(WIT_BUILD_TESTS)
  set(profile_test_header "${CMAKE_CURRENT_BINARY_DIR}/generated/profile_expectations.hpp")
  set(profile_test_inputs
      "${WIT_ROBOT_PROFILE}" "${WIT_CALIBRATION_PROFILE}" "${WIT_DEPLOYMENT_PROFILE}"
      "${WIT_GRAVITY_PROFILE}" "${WIT_MIT_PROFILE}" "${WIT_POSVEL_PROFILE}")
  set(profile_test_generator "${CMAKE_CURRENT_SOURCE_DIR}/tests/cpp/profile_expectations.py")
  add_custom_command(
    OUTPUT "${profile_test_header}"
    COMMAND "${Python3_EXECUTABLE}" "${profile_test_generator}"
            "${profile_test_header}" ${profile_test_inputs}
    DEPENDS "${profile_test_generator}" "${profile_inputs}" ${profile_test_inputs}
    VERBATIM
  )
  add_executable(wit_runtime_test tests/cpp/test_runtime.cpp "${profile_test_header}")
  target_include_directories(wit_runtime_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")
  target_compile_options(wit_runtime_test PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/UNDEBUG>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-UNDEBUG>)
  target_link_libraries(wit_runtime_test PRIVATE WIT::runtime)
  add_test(NAME wit_runtime_test COMMAND wit_runtime_test)
  # Keep the optional Wit_Rebot_HT product files buildable without selecting them
  # as the active robot or requiring HighTorque hardware/SDK at test time.
  add_test(
    NAME wit_rebot_ht_profile_generation_test
    COMMAND "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/cmake/generate_wit_profile.py"
            --robot
            "${CMAKE_SOURCE_DIR}/configs/robots/Wit_Rebot_HT_v1.yaml"
            --calibration
            "${CMAKE_SOURCE_DIR}/configs/calibrations/Wit_Rebot_HT_arm.yaml"
            --gravity
            "${CMAKE_SOURCE_DIR}/configs/controllers/Wit_Rebot_HT/gravity.yaml"
            --mit
            "${CMAKE_SOURCE_DIR}/configs/controllers/Wit_Rebot_HT/mit.yaml"
            --posvel
            "${CMAKE_SOURCE_DIR}/configs/controllers/Wit_Rebot_HT/posvel.yaml"
            --safety
            "${CMAKE_SOURCE_DIR}/configs/controllers/Wit_Rebot_HT/safety.yaml"
            --deployment
            "${CMAKE_SOURCE_DIR}/configs/deployments/Wit_Rebot_HT_linux.yaml"
            --output
            "${CMAKE_CURRENT_BINARY_DIR}/generated/wit_rebot_ht_profile_test.cpp"
  )
  if(WIT_WITH_PINOCCHIO)
    add_test(
      NAME witd_fk_preview_test
      COMMAND witd --fk-preview --joints 0,0,0,0,0,0
    )
  endif()
endif()

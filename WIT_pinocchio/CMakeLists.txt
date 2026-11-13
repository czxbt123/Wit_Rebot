if(NOT WIT_WITH_PINOCCHIO)
  return()
endif()

# Some cmeel Pinocchio exports reference coal::coal before importing it when
# ROS and Python prefixes are mixed, so normalize that dependency first.
find_package(coal REQUIRED)
if(TARGET coal::coal)
  set_property(TARGET coal::coal PROPERTY IMPORTED_GLOBAL TRUE)
else()
  list(GET coal_LIBRARIES 0 WIT_COAL_LIBRARY)
  add_library(coal::coal SHARED IMPORTED GLOBAL)
  set_target_properties(coal::coal PROPERTIES
    IMPORTED_LOCATION "${WIT_COAL_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${coal_INCLUDE_DIRS}"
  )
endif()

find_package(pinocchio REQUIRED)
foreach(WIT_PINOCCHIO_TARGET
    pinocchio::pinocchio
    pinocchio::pinocchio_headers
    pinocchio::pinocchio_default)
  if(TARGET ${WIT_PINOCCHIO_TARGET})
    set_property(TARGET ${WIT_PINOCCHIO_TARGET} PROPERTY IMPORTED_GLOBAL TRUE)
  endif()
endforeach()

add_library(wit_pinocchio_cpp
  src_cpp/pinocchio_gravity_model.cpp
  src_cpp/pinocchio_kinematics_model.cpp
)
add_library(WIT::pinocchio ALIAS wit_pinocchio_cpp)

target_include_directories(wit_pinocchio_cpp
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_features(wit_pinocchio_cpp PUBLIC cxx_std_17)
target_compile_options(wit_pinocchio_cpp PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(wit_pinocchio_cpp PUBLIC WIT_WITH_PINOCCHIO=1)
target_link_libraries(wit_pinocchio_cpp PUBLIC
  WIT::control
  pinocchio::pinocchio
)

if(TARGET wit_replay_compare)
  target_link_libraries(wit_replay_compare PRIVATE WIT::pinocchio)
endif()

if(WIT_BUILD_TESTS)
  add_executable(wit_pinocchio_cpp_test tests_cpp/test_pinocchio_models.cpp)
  target_link_libraries(wit_pinocchio_cpp_test PRIVATE WIT::pinocchio)
  target_compile_definitions(wit_pinocchio_cpp_test PRIVATE
    WIT_TEST_URDF_PATH="${CMAKE_SOURCE_DIR}/WIT_description/urdf/ReBot_Arm_WIT.urdf"
  )
  add_test(NAME wit_pinocchio_cpp_test COMMAND wit_pinocchio_cpp_test)
endif()

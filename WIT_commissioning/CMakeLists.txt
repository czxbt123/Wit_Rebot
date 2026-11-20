if(WIT_WITH_PINOCCHIO)
  # J4 MIT auto-tuning is a commissioning executable, not part of the runtime
  # library. It reuses the production runtime and Pinocchio implementations.
  add_executable(
    wit_mit_j4_tuner
    tuning/cpp/mit_j4_tuner.cpp
  )
  target_link_libraries(
    wit_mit_j4_tuner PRIVATE WIT::runtime WIT::pinocchio
  )
  target_compile_definitions(
    wit_mit_j4_tuner PRIVATE
    WIT_DEFAULT_URDF_PATH="${CMAKE_SOURCE_DIR}/WIT_description/urdf/ReBot_Arm_WIT.urdf"
  )
endif()

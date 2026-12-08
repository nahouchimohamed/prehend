cmake_minimum_required(VERSION 3.16)
project(prehend VERSION 0.5.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(PREHEND_SANITIZE "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

add_library(prehend_core
  src/version.cpp
)
add_library(prehend::core ALIAS prehend_core)
set_target_properties(prehend_core PROPERTIES EXPORT_NAME core)
target_include_directories(prehend_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_options(prehend_core PRIVATE -Wall -Wextra -Wpedantic)

if(PREHEND_SANITIZE)
  target_compile_options(prehend_core PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(prehend_core PUBLIC -fsanitize=address,undefined)
endif()

enable_testing()
add_executable(prehend_tests
  tests/main.cpp
  tests/test_smoke.cpp
  tests/test_math.cpp
  tests/test_kinematics_fk.cpp
  tests/test_kinematics_ik.cpp
  tests/test_kinematics_roundtrip.cpp
  tests/test_kinematics_limits.cpp
  tests/test_kinematics_boundary.cpp
  tests/test_kinematics_jacobian.cpp
  tests/test_kinematics_reach.cpp
  tests/test_trajectory_trapezoid.cpp
  tests/test_trajectory_sync.cpp
  tests/test_trajectory_cartesian.cpp
  tests/test_trajectory_jerk.cpp
  tests/test_control_pid.cpp
  tests/test_control_plant.cpp
  tests/test_control_feedforward.cpp
  tests/test_estimator.cpp
  tests/test_dynamics_mass.cpp
  tests/test_dynamics_payload.cpp
  tests/test_dynamics_plant.cpp
  tests/test_control_computed_torque.cpp
  tests/test_hal_interface.cpp
  tests/test_sim_hal.cpp
  tests/test_sim_hal_noise.cpp
  tests/test_scheduler.cpp
  tests/test_config_validate.cpp
  tests/test_catalog.cpp
  tests/test_catalog_reject.cpp
  tests/test_tool_grasp.cpp
  tests/test_tool_retry.cpp
  tests/test_vision_filter.cpp
  tests/test_vision_calib.cpp
  tests/test_vision_calib_noise.cpp
  tests/test_tool_tcp.cpp
  tests/test_tool_tcp_recover.cpp
  tests/test_safety_limits.cpp
  tests/test_safety_stops.cpp
  tests/test_alarms.cpp
  tests/test_cell_fsm.cpp
  tests/test_cell_curtain.cpp
  tests/test_cell_homing.cpp
  tests/test_cell_cycle.cpp
  tests/test_cell_shelf.cpp
  tests/test_cell_job.cpp
  tests/test_cell_recovery.cpp
  tests/test_cell_e2e.cpp
  tests/test_cell_curtain_mid.cpp
  tests/test_cell_fault_storm.cpp
  tests/test_telemetry.cpp
  tests/test_collision.cpp
  tests/test_collision_traj.cpp
  tests/test_planner_approach.cpp
  tests/test_planner_order.cpp
  tests/test_trajectory_overlap.cpp
  tests/test_payload_limits.cpp
  tests/test_overlap_cycle.cpp
  tests/test_svg.cpp
  tests/test_svg_plots.cpp
  tests/test_svg_golden.cpp
  tests/test_conveyor_belt.cpp
  tests/test_conveyor_predict.cpp
  tests/test_conveyor_intercept.cpp
  tests/test_conveyor_follow.cpp
  tests/test_conveyor_job.cpp
  tests/test_conveyor_speed.cpp
  tests/test_following.cpp
  tests/test_precompute.cpp
  tests/test_soak.cpp
  tests/test_teach.cpp
  tests/test_jog.cpp
  tests/test_home_offsets.cpp
  tests/test_jog_guard.cpp
  tests/test_jobs_queue.cpp
  tests/test_jobs_preempt.cpp
  tests/test_jobs_recipe.cpp
  tests/test_diagnostics.cpp
  tests/test_diagnostics_store.cpp
  tests/test_jobs_resume.cpp
  tests/test_modbus_codec.cpp
  tests/test_modbus_regs.cpp
  tests/test_modbus_transport.cpp
  tests/test_modbus_client.cpp
  tests/test_ssm.cpp
  tests/test_ssm_collab.cpp
  tests/test_ssm_zones.cpp
  tests/test_time_scale.cpp
  tests/test_property.cpp
)
target_include_directories(prehend_tests PRIVATE third_party)
target_link_libraries(prehend_tests PRIVATE prehend_core)
target_compile_options(prehend_tests PRIVATE -Wall -Wextra -Wpedantic)
if(PREHEND_SANITIZE)
  target_compile_options(prehend_tests PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(prehend_tests PUBLIC -fsanitize=address,undefined)
endif()
add_test(NAME prehend_tests COMMAND prehend_tests)

add_executable(prehend_cli apps/prehend_cli.cpp)
add_executable(prehend_bench apps/prehend_bench.cpp)
target_include_directories(prehend_bench PRIVATE third_party)
target_link_libraries(prehend_bench PRIVATE prehend_core)
target_compile_options(prehend_bench PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(prehend_cli PRIVATE third_party)
target_link_libraries(prehend_cli PRIVATE prehend_core)
target_compile_options(prehend_cli PRIVATE -Wall -Wextra -Wpedantic)

# Exported package: PrehendConfig.cmake
include(GNUInstallDirs)
install(TARGETS prehend_core prehend_cli
  EXPORT PrehendTargets
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY include/prehend DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT PrehendTargets FILE PrehendTargets.cmake NAMESPACE prehend:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Prehend)
include(CMakePackageConfigHelpers)
write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/PrehendConfigVersion.cmake"
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/PrehendConfig.cmake" "include(\"\${CMAKE_CURRENT_LIST_DIR}/PrehendTargets.cmake\")\n")
install(FILES
  "${CMAKE_CURRENT_BINARY_DIR}/PrehendConfig.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/PrehendConfigVersion.cmake"
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Prehend
)

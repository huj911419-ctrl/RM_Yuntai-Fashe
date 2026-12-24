cmake_minimum_required(VERSION 3.21)
project(robot_control_host_tests LANGUAGES C)
enable_testing()
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
get_filename_component(REPO "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)

# This library deliberately has NO vendor, HAL, CMSIS or RTOS include paths.
# A hardware dependency in a portable component must fail this build.
add_library(portable_control STATIC
    ${REPO}/module/parameter_link/parameter_link.c
    ${REPO}/module/bench_trial/bench_trial.c
    ${REPO}/module/fire_budget/fire_budget.c
    ${REPO}/module/friction_recorder/friction_recorder.c
    ${REPO}/module/shot_measurement/shot_measurement.c
    ${REPO}/module/shot_tracker/shot_tracker.c
    ${REPO}/module/fire_permission/fire_permission.c
    ${REPO}/module/feeder_control/feeder_control.c
    ${REPO}/module/control_recorder/control_recorder.c
    ${REPO}/module/control_authority/control_authority.c
    ${REPO}/module/parameter_store/parameter_store.c
    ${REPO}/application/parameters/friction_profile.c
    ${REPO}/module/yaw_angle/yaw_angle.c
    ${REPO}/module/loop_stats/loop_stats.c
    ${REPO}/module/event_history/event_history.c
    ${REPO}/module/text_console/text_console.c
    ${REPO}/module/bmi088_sensor/bmi088_sensor.c
    ${REPO}/module/attitude/attitude.c
    ${REPO}/module/vofa/vofa.c
    ${REPO}/module/speed_ready/speed_ready.c
    ${REPO}/module/dbus_input/dbus_input.c
    ${REPO}/module/yaw_rate/yaw_rate.c
    ${REPO}/application/robot_cmd/friction_remote.c
    ${REPO}/application/friction_bench/friction_control.c
    ${REPO}/application/friction_bench/friction_monitor.c)
target_sources(portable_control PRIVATE ${REPO}/application/friction_bench/friction_log_stats.c)
target_include_directories(portable_control PUBLIC ${REPO}/module/motor/dji_speed_group)
target_include_directories(portable_control PUBLIC
    ${REPO}/module/parameter_link
    ${REPO}/module/bench_trial ${REPO}/module/fire_budget
    ${REPO}/module/friction_recorder
    ${REPO}/module/shot_measurement
    ${REPO}/module/shot_tracker
    ${REPO}/module/fire_permission
    ${REPO}/module/feeder_control
    ${REPO}/module/control_recorder
    ${REPO}/module/control_authority
    ${REPO}/module/parameter_store
    ${REPO}/application/parameters
    ${REPO}/module/yaw_angle
    ${REPO}/module/loop_stats
    ${REPO}/module/event_history
    ${REPO}/module/text_console
    ${REPO}/module/imu_sample
    ${REPO}/module/bmi088_sensor
    ${REPO}/module/attitude
    ${REPO}/module/vofa
    ${REPO}/module/speed_ready
    ${REPO}/module/dbus_input
    ${REPO}/module/yaw_rate
    ${REPO}/application/gimbal_control
    ${REPO}/application/robot_cmd
    ${REPO}/application/friction_bench)

target_sources(portable_control PRIVATE
    ${REPO}/module/gimbal_servo/gimbal_servo.c
    ${REPO}/module/gimbal_trajectory/gimbal_trajectory.c
    ${REPO}/module/dm_mit/dm_mit.c
    ${REPO}/module/dm_mit_drive/dm_mit_drive.c
    ${REPO}/module/ht_fdcan/ht_fdcan.c
    ${REPO}/module/ht_fdcan/ht_fdcan_drive.c
    ${REPO}/module/yaw_velocity_cascade/yaw_velocity_cascade.c
    ${REPO}/module/feeder_drive/feeder_drive.c
    ${REPO}/application/gimbal_dual/dual_runtime.c
    ${REPO}/module/imu_pipeline/imu_pipeline.c
    ${REPO}/application/gimbal_control/dual_gimbal.c
    ${REPO}/application/robot_cmd/dual_remote.c
    ${REPO}/application/robot_cmd/gimbal_vision.c
    ${REPO}/module/master_machine/vision_protocol_26.c
    ${REPO}/module/referee/crc_ref.c)
target_include_directories(portable_control PUBLIC
    ${REPO}/module/gimbal_servo ${REPO}/module/gimbal_trajectory
    ${REPO}/module/dm_mit ${REPO}/module/master_machine ${REPO}/module/referee
    ${REPO}/module/dm_mit_drive ${REPO}/module/ht_fdcan ${REPO}/module/yaw_velocity_cascade ${REPO}/module/imu_pipeline ${REPO}/application/gimbal_dual
    ${REPO}/module/feeder_drive)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(portable_control PRIVATE -Wall -Wextra -Werror -pedantic)
    target_link_libraries(portable_control PUBLIC m)
else()
    message(FATAL_ERROR "Use a host GCC/Clang compiler; embedded ARM GCC cannot run host tests")
endif()

function(control_test name)
    add_executable(${name} ${ARGN})
    target_link_libraries(${name} PRIVATE portable_control)
    target_compile_options(${name} PRIVATE -Wall -Wextra -Werror -pedantic -UNDEBUG)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

control_test(bench_trial ${REPO}/tests/bench_trial/test_trial.c)
control_test(fire_budget ${REPO}/tests/fire_budget/test_budget.c)
control_test(fire_budget_contract ${REPO}/tests/fire_budget/test_contract.c ${REPO}/tests/feeder/virtual_feeder.c)
target_include_directories(fire_budget_contract PRIVATE ${REPO}/tests/feeder)

control_test(fire_feeder_contract ${REPO}/tests/fire_permission/test_feeder_contract.c ${REPO}/tests/feeder/virtual_feeder.c)
target_include_directories(fire_feeder_contract PRIVATE ${REPO}/tests/feeder)
control_test(shot_measurement ${REPO}/tests/shot/test_measurement.c)
control_test(shot_tracker ${REPO}/tests/shot/test_tracker.c)
control_test(shot_observation_contract ${REPO}/tests/shot/test_contract.c ${REPO}/tests/feeder/virtual_feeder.c)
target_include_directories(shot_observation_contract PRIVATE ${REPO}/tests/feeder)
control_test(fire_permission ${REPO}/tests/fire_permission/test_permission.c)
control_test(feeder_control ${REPO}/tests/feeder/test_feeder.c ${REPO}/tests/feeder/virtual_feeder.c)
control_test(feeder_simulation ${REPO}/tests/feeder/run_feeder.c ${REPO}/tests/feeder/virtual_feeder.c)

control_test(gimbal_servo ${REPO}/tests/gimbal_dual/test_servo.c)
control_test(control_recorder ${REPO}/tests/recorder/test_recorder.c)
control_test(dual_gimbal ${REPO}/tests/gimbal_dual/test_dual.c)
target_include_directories(dual_gimbal PRIVATE ${REPO}/application/gimbal_dual)
control_test(dual_gimbal_inputs ${REPO}/tests/gimbal_dual/test_inputs.c)
control_test(dm_mit ${REPO}/tests/gimbal_dual/test_mit.c)
control_test(ht_fdcan ${REPO}/tests/ht_fdcan/test_ht_fdcan.c)
control_test(ht_fdcan_drive ${REPO}/tests/ht_fdcan/test_ht_fdcan_drive.c)
control_test(yaw_velocity_cascade ${REPO}/tests/yaw_velocity_cascade/test_yaw_velocity_cascade.c)
control_test(yaw_c2_integration ${REPO}/tests/gimbal_dual/test_yaw_c2_integration.c)
target_include_directories(yaw_c2_integration PRIVATE ${REPO}/application/gimbal_dual)
control_test(feeder_drive ${REPO}/tests/feeder/test_feeder_drive.c)
control_test(dual_gimbal_simulation ${REPO}/tests/gimbal_dual/test_simulation.c)

add_executable(vision_replay ${REPO}/tests/vision/replay_vision.c
    ${REPO}/tests/virtual_gimbal/virtual_hardware.c ${REPO}/tests/imu/fake_bmi088.c)
target_link_libraries(vision_replay PRIVATE portable_control)
target_include_directories(vision_replay PRIVATE ${REPO}/tests/imu ${REPO}/tests/virtual_gimbal)
target_compile_options(vision_replay PRIVATE -Wall -Wextra -Werror -pedantic -UNDEBUG)

add_executable(virtual_gimbal
    ${REPO}/tests/virtual_gimbal/run_virtual.c
    ${REPO}/tests/virtual_gimbal/virtual_hardware.c
    ${REPO}/tests/imu/fake_bmi088.c)
target_link_libraries(virtual_gimbal PRIVATE portable_control)
target_include_directories(virtual_gimbal PRIVATE ${REPO}/tests/imu)
target_compile_options(virtual_gimbal PRIVATE -Wall -Wextra -Werror -pedantic -UNDEBUG)
add_test(NAME virtual_gimbal_baseline COMMAND virtual_gimbal)
control_test(dual_runtime_contracts ${REPO}/tests/virtual_gimbal/test_runtime.c
    ${REPO}/tests/virtual_gimbal/virtual_hardware.c ${REPO}/tests/imu/fake_bmi088.c)
target_include_directories(dual_runtime_contracts PRIVATE ${REPO}/tests/imu)
foreach(scenario fixed step ramp reverse manual base saturation)
    add_test(NAME virtual_${scenario} COMMAND virtual_gimbal --scenario ${scenario})
endforeach()
foreach(fault can feedback_yaw feedback_pitch imu imu_stale remote vision task nan limit motor_error hot vision_loss vision_crc reference)
    add_test(NAME virtual_fault_${fault} COMMAND virtual_gimbal --fault ${fault})
endforeach()
foreach(gate observe uncommissioned)
    add_test(NAME virtual_gate_${gate} COMMAND virtual_gimbal --${gate} 1)
endforeach()


control_test(vofa ${REPO}/tests/vofa/test_vofa.c)
control_test(control_authority ${REPO}/tests/control_authority/test_control_authority.c)
control_test(parameter_store ${REPO}/tests/parameter_store/test_parameter_store.c)
control_test(friction_profile ${REPO}/tests/parameters/test_friction_profile.c)
control_test(profile_service ${REPO}/tests/parameters/test_profile_service.c
    ${REPO}/application/parameters/friction_profile_service.c)
target_include_directories(profile_service PRIVATE ${REPO}/module/motor/dji_speed_group ${REPO}/application)
control_test(runtime_history ${REPO}/tests/runtime/test_runtime.c)
control_test(yaw_angle ${REPO}/tests/yaw_angle/test_yaw_angle.c)
control_test(attitude ${REPO}/tests/imu/test_attitude.c)
control_test(bmi088_sensor ${REPO}/tests/imu/test_bmi088_sensor.c ${REPO}/tests/imu/fake_bmi088.c)
target_include_directories(bmi088_sensor PRIVATE ${REPO}/tests/imu)
control_test(imu_port ${REPO}/tests/imu/test_imu_port.c ${REPO}/bsp/imu_port/imu_port.c)
target_include_directories(imu_port PRIVATE ${REPO}/tests/imu/stubs ${REPO}/bsp/imu_port)
control_test(control_stress ${REPO}/tests/robustness/test_control_stress.c)
add_test(NAME control_stress_seed_20260929 COMMAND control_stress 20260929)
add_test(NAME control_stress_seed_4294967295 COMMAND control_stress 4294967295)
control_test(text_console ${REPO}/tests/diagnostics/test_text_console.c)
control_test(friction_log_stats ${REPO}/tests/diagnostics/test_friction_log_stats.c)
control_test(friction_recorder ${REPO}/tests/friction_recorder/test_recorder.c)
control_test(usb_console_port ${REPO}/tests/diagnostics/test_usb_console_port.c ${REPO}/bsp/usb_console_port/usb_console_port.c)
target_include_directories(usb_console_port PRIVATE ${REPO}/tests/diagnostics/stubs ${REPO}/bsp/usb_console_port)
control_test(bt_console_port
    ${REPO}/tests/diagnostics/test_bt_console_port.c
    ${REPO}/bsp/bt_console_port/bt_console_port.c
    ${REPO}/application/diagnostics/diagnostics.c
    ${REPO}/application/runtime/runtime_events.c)
target_include_directories(bt_console_port PRIVATE
    ${REPO}/tests/diagnostics/bt_stubs
    ${REPO}/bsp/bt_console_port
    ${REPO}/application/diagnostics
    ${REPO}/application/runtime
    ${REPO}/bsp/board_status
    ${REPO}/bsp/usb_console_port
    ${REPO}/bsp/control_platform)
control_test(diagnostics
    ${REPO}/tests/diagnostics/test_diagnostics.c
    ${REPO}/application/diagnostics/diagnostics.c
    ${REPO}/application/friction_bench/friction_diagnostics.c)
target_include_directories(diagnostics PRIVATE
    ${REPO}/application/diagnostics
    ${REPO}/bsp/board_status ${REPO}/bsp/usb_console_port
    ${REPO}/bsp/control_platform ${REPO}/module/motor/dji_speed_group)
control_test(friction_usb_log
    ${REPO}/application/friction_bench/friction_parameters.c
    ${REPO}/application/friction_bench/friction_record_diagnostics.c
    ${REPO}/tests/diagnostics/test_friction_usb_log.c
    ${REPO}/application/diagnostics/diagnostics.c
    ${REPO}/application/runtime/runtime_events.c
    ${REPO}/application/friction_bench/friction_diagnostics.c
    ${REPO}/application/friction_bench/friction_status_text.c
    ${REPO}/application/friction_bench/friction_usb_command.c
    ${REPO}/application/friction_bench/friction_usb_log.c)
target_include_directories(friction_usb_log PRIVATE
    ${REPO}/application/diagnostics ${REPO}/application/runtime
    ${REPO}/bsp/board_status ${REPO}/bsp/usb_console_port
    ${REPO}/bsp/control_platform ${REPO}/module/motor/dji_speed_group)
control_test(friction_usb_control
    ${REPO}/application/friction_bench/friction_parameters.c
    ${REPO}/tests/friction_bench/test_usb_control.c
    ${REPO}/application/friction_bench/friction.c
    ${REPO}/application/friction_bench/friction_usb_command.c
    ${REPO}/application/runtime/runtime_events.c)
target_include_directories(friction_usb_control PRIVATE
    ${REPO}/application/runtime ${REPO}/bsp/control_platform ${REPO}/module/motor/dji_speed_group)
add_test(NAME friction_usb_startup_idle COMMAND friction_usb_control --idle)
add_test(NAME friction_usb_startup_wrap COMMAND friction_usb_control --wrap)
add_test(NAME friction_usb_startup_offline COMMAND friction_usb_control --offline)
add_test(NAME friction_usb_syntax COMMAND friction_usb_control --syntax)
add_test(NAME friction_usb_parameters COMMAND friction_usb_control --parameters)
control_test(friction_remote ${REPO}/tests/friction_remote/test_remote.c)
control_test(friction_remote_application ${REPO}/tests/friction_remote/test_application.c
    ${REPO}/application/friction_bench/friction.c
    ${REPO}/application/friction_bench/friction_remote_bench.c
    ${REPO}/application/friction_bench/friction_usb_command.c
    ${REPO}/application/runtime/runtime_events.c)
target_include_directories(friction_remote_application PRIVATE
    ${REPO}/application/runtime ${REPO}/bsp/control_platform ${REPO}/bsp/friction_remote_port)
add_test(NAME friction_remote_application_wrap COMMAND friction_remote_application --wrap)
control_test(friction_remote_port ${REPO}/tests/friction_remote/test_port.c
    ${REPO}/bsp/friction_remote_port/friction_remote_port.c)
target_include_directories(friction_remote_port PRIVATE
    ${REPO}/tests/friction_remote/stubs ${REPO}/bsp/friction_remote_port)
foreach(name diagnostics friction_usb_log)
    target_sources(${name} PRIVATE ${REPO}/tests/diagnostics/friction_remote_stub.c)
    target_include_directories(${name} PRIVATE ${REPO}/bsp/friction_remote_port)
endforeach()
control_test(speed_ready ${REPO}/tests/speed_ready/test_speed_ready.c)
add_executable(pid_saturation
    ${REPO}/tests/friction_bench/test_pid_saturation.c
    ${REPO}/module/algorithm/controller.c)
target_include_directories(pid_saturation PRIVATE
    ${REPO}/tests/friction_bench/stubs ${REPO}/module/algorithm)
target_compile_options(pid_saturation PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_link_libraries(pid_saturation PRIVATE m)
add_test(NAME pid_saturation COMMAND pid_saturation)

add_executable(pitch_aim
    ${REPO}/tests/friction_bench/test_pitch_aim.c
    ${REPO}/application/friction_bench/pitch_aim_core.c
    ${REPO}/module/gimbal_trajectory/gimbal_trajectory.c)
target_include_directories(pitch_aim PRIVATE
    ${REPO}/application/friction_bench
    ${REPO}/module/gimbal_trajectory
    ${REPO}/module/gimbal_lqr_eso/include)
target_link_libraries(pitch_aim PRIVATE gimbal_lqr_core)
target_compile_options(pitch_aim PRIVATE -Wall -Wextra -Werror -pedantic -UNDEBUG)
add_test(NAME pitch_aim COMMAND pitch_aim)

foreach(variant configured unconfigured)
    set(name friction_${variant})
    add_executable(${name}
        ${REPO}/tests/friction_bench/test_friction.c
        ${REPO}/application/friction_bench/friction_record_diagnostics.c
        ${REPO}/application/friction_bench/friction.c
        ${REPO}/application/friction_bench/friction_usb_command.c
        ${REPO}/application/friction_bench/friction_debug.c
        ${REPO}/application/parameters/friction_profile_service.c
        ${REPO}/module/motor/dji_speed_group/dji_speed_group.c
        ${REPO}/module/motor/DJImotor/dji_motor.c
        ${REPO}/module/algorithm/controller.c
        ${REPO}/bsp/control_platform/control_platform.c)
    target_link_libraries(${name} PRIVATE portable_control)
    target_include_directories(${name} PRIVATE
        ${REPO}/tests/friction_bench/stubs
        ${REPO}/module/motor/dji_speed_group
        ${REPO}/module/motor/DJImotor
        ${REPO}/module/motor
        ${REPO}/module/algorithm
        ${REPO}/bsp/control_platform)
    # Feature variants omit test helpers; mock logs discard their arguments.
    # Driver headers also use GNU binary literals, so omit -pedantic here only.
    target_compile_options(${name} PRIVATE -Wall -Wextra -Werror -Wno-unused-function -Wno-unused-variable -UNDEBUG)
    if(variant STREQUAL "configured")
        target_compile_options(${name} PRIVATE -include ${REPO}/tests/friction_bench/test_config.h)
    else()
        target_compile_definitions(${name} PRIVATE TEST_UNCONFIGURED)
        target_compile_options(${name} PRIVATE -include ${REPO}/tests/friction_bench/test_unconfigured_config.h)
    endif()
    add_test(NAME ${name} COMMAND ${name})
endforeach()

foreach(name diagnostics friction_configured friction_unconfigured runtime_history)
    target_sources(${name} PRIVATE ${REPO}/application/runtime/runtime_events.c)
    target_include_directories(${name} PRIVATE ${REPO}/application/runtime ${REPO}/bsp/control_platform)
endforeach()

# Separate virtual process: reuses the real FrictionTask / driver / PID sources.
get_target_property(FRICTION_VIRTUAL_SOURCES friction_configured SOURCES)
list(FILTER FRICTION_VIRTUAL_SOURCES EXCLUDE REGEX "tests/friction_bench/test_friction.c$")
get_target_property(FRICTION_VIRTUAL_INCLUDES friction_configured INCLUDE_DIRECTORIES)
get_target_property(FRICTION_VIRTUAL_OPTIONS friction_configured COMPILE_OPTIONS)
add_executable(friction_virtual ${FRICTION_VIRTUAL_SOURCES}
    ${REPO}/tests/virtual_friction/virtual_friction.c ${REPO}/tests/virtual_friction/run_virtual_friction.c)
target_include_directories(friction_virtual PRIVATE ${FRICTION_VIRTUAL_INCLUDES} ${REPO}/tests/virtual_friction)
target_compile_options(friction_virtual PRIVATE ${FRICTION_VIRTUAL_OPTIONS})
target_link_libraries(friction_virtual PRIVATE portable_control)
foreach(scenario RANGE 0 9)
    add_test(NAME friction_virtual_${scenario} COMMAND friction_virtual 1 1 ${scenario})
endforeach()


find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME friction_model_identification COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/virtual_friction/test_identification.py $<TARGET_FILE:friction_virtual>)
add_test(NAME friction_virtual_tools COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/virtual_friction/test_tools.py $<TARGET_FILE:friction_virtual>)
add_test(NAME friction_log_analyzer COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/friction_analysis/test_analyzer.py $<TARGET_FILE:friction_usb_log>)
add_test(NAME friction_scope_tools COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/friction_recorder/test_scope.py $<TARGET_FILE:friction_usb_log> $<TARGET_FILE:friction_configured>)
add_test(NAME friction_rx_feedback COMMAND friction_configured --rx-feedback)
add_test(NAME vision_offline_tool COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/vision/test_vision_tool.py $<TARGET_FILE:vision_replay>)
add_test(NAME hardware_record_checker COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/recorder/test_profile.py)
add_test(NAME recorder_tools COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/recorder/test_recording.py)
add_test(NAME offline_report COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/build_system/test_verify_offline.py)
add_test(NAME gimbal_metrics COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/gimbal_dual/test_metrics.py)
add_test(NAME profile_client COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/parameters/test_profiles.py)
add_test(NAME architecture_boundaries COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/check_architecture.py)
if(UNIX)
    find_program(FIRMWARE_TEST_MAKE NAMES gmake make)
    if(FIRMWARE_TEST_MAKE)
        add_test(NAME firmware_incremental_build
            COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/build_system/test_incremental.py --make ${FIRMWARE_TEST_MAKE})
    endif()
endif()

# Build the same fixtures under isolated feature selections. Production control
# algorithms keep their dependencies; switches belong to application composition.
function(feature_test name base)
    get_target_property(sources ${base} SOURCES)
    get_target_property(includes ${base} INCLUDE_DIRECTORIES)
    get_target_property(options ${base} COMPILE_OPTIONS)
    add_executable(${name} ${sources})
    target_link_libraries(${name} PRIVATE portable_control)
    target_include_directories(${name} PRIVATE ${includes})
    target_compile_options(${name} PRIVATE ${options})
    target_compile_definitions(${name} PRIVATE ${ARGN})
    add_test(NAME ${name} COMMAND ${name})
endfunction()

feature_test(switch_friction_remote_off friction_remote_application BENCH_ENABLE_FRICTION_REMOTE=0)
feature_test(switch_friction_usb_default friction_usb_control BENCH_ENABLE_FRICTION_REMOTE=0)
feature_test(switch_friction_remote_f2 friction_remote_application BENCH_ENABLE_F1=0 BENCH_ENABLE_F3=0)
feature_test(switch_friction_remote_group_off friction_remote_application BENCH_ENABLE_FRICTION=0)
feature_test(switch_friction_remote_usb_off friction_remote_application BENCH_ENABLE_USB=0)
feature_test(switch_f1 friction_configured BENCH_ENABLE_F2=0 BENCH_ENABLE_F3=0)
feature_test(switch_parameters_off friction_configured BENCH_ENABLE_PARAMETERS=0)
feature_test(switch_friction_parameters_disabled friction_usb_control BENCH_ENABLE_PARAMETERS=0)
add_test(NAME friction_parameter_disabled COMMAND switch_friction_parameters_disabled --parameters-disabled)
feature_test(switch_friction_usb_off friction_configured BENCH_ENABLE_USB=0)
add_test(NAME friction_scope_usb_off COMMAND switch_friction_usb_off --scope-manual)
add_test(NAME friction_scope_fault COMMAND friction_configured --scope-fault)
add_test(NAME friction_scope_manual COMMAND friction_configured --scope-manual)
feature_test(switch_rtt_off friction_configured BENCH_ENABLE_RTT_COMMAND=0)
feature_test(switch_commands_off friction_configured BENCH_ENABLE_RTT_COMMAND=0 BENCH_ENABLE_VOFA=0)
feature_test(switch_f2 friction_configured BENCH_ENABLE_F1=0 BENCH_ENABLE_F3=0)
feature_test(switch_f3 friction_configured BENCH_ENABLE_F1=0 BENCH_ENABLE_F2=0)
feature_test(switch_friction_off friction_configured BENCH_ENABLE_FRICTION=0)
feature_test(switch_wheels_off friction_configured BENCH_ENABLE_F1=0 BENCH_ENABLE_F2=0 BENCH_ENABLE_F3=0)
feature_test(switch_friction_debug_off friction_configured BENCH_ENABLE_VOFA=0 BENCH_ENABLE_SPEED_READY=0)
feature_test(switch_disabled_reports diagnostics TEST_MODULE_SWITCHES
    BENCH_ENABLE_YAW=0 BENCH_ENABLE_REMOTE=0 BENCH_ENABLE_IMU=0
    BENCH_ENABLE_FRICTION=0 BENCH_ENABLE_EVENT_HISTORY=0 BENCH_ENABLE_BOARD_DIAGNOSTICS=0)
feature_test(switch_usb_off diagnostics TEST_MODULE_SWITCHES BENCH_ENABLE_USB=0 BENCH_ENABLE_EVENT_HISTORY=0)
feature_test(switch_usb_log_default2 friction_usb_log BENCH_FRICTION_USB_LOG_MODE=2)

control_test(dual_task_integration ${REPO}/tests/virtual_gimbal/test_task.c
    ${REPO}/application/gimbal_dual/gimbal_parameters.c
    ${REPO}/application/gimbal_dual/gimbal.c ${REPO}/tests/virtual_gimbal/virtual_hardware.c
    ${REPO}/tests/imu/fake_bmi088.c)
target_include_directories(dual_task_integration PRIVATE ${REPO}/application ${REPO}/application/gimbal_dual ${REPO}/application/runtime ${REPO}/bsp/control_platform
    ${REPO}/bsp/dual_gimbal_port ${REPO}/tests/imu)
feature_test(dual_task_usb_off dual_task_integration BENCH_ENABLE_USB=0)
feature_test(dual_task_parameters_off dual_task_integration BENCH_ENABLE_PARAMETERS=0)
control_test(dual_hardware_profile ${REPO}/tests/virtual_gimbal/test_hardware_profile.c
    ${REPO}/application/gimbal_dual/hardware_config.c)
target_include_directories(dual_hardware_profile PRIVATE ${REPO}/application ${REPO}/application/gimbal_dual)
foreach(profile observe controlled)
    control_test(dual_port_${profile} ${REPO}/tests/virtual_gimbal/test_port.c
        ${REPO}/bsp/dual_gimbal_port/dual_gimbal_port.c)
    target_include_directories(dual_port_${profile} PRIVATE ${REPO}/tests/virtual_gimbal/stubs ${REPO}/bsp/dual_gimbal_port)
    # Deliberately conflicting flag verifies OBSERVE wins even if someone overrides a build flag.
    target_compile_definitions(dual_port_${profile} PRIVATE GIMBAL_CONTROLLED_BUILD=1)
    if(profile STREQUAL "observe")
        target_compile_definitions(dual_port_${profile} PRIVATE ROBOT_GIMBAL_OBSERVE)
    endif()
    add_test(NAME dual_port_${profile}_off COMMAND dual_port_${profile} off)
    add_test(NAME dual_port_${profile}_locked COMMAND dual_port_${profile} locked)
endforeach()
add_test(NAME virtual_metrics COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/virtual_gimbal/test_metrics.py)
add_test(NAME virtual_parameter_sweep COMMAND ${Python3_EXECUTABLE} ${REPO}/tools/gimbal/run_virtual_suite.py
    --binary $<TARGET_FILE:virtual_gimbal> --output ${CMAKE_BINARY_DIR}/virtual-sweep)
control_test(dual_imu_application ${REPO}/tests/imu/test_gimbal_imu.c ${REPO}/tests/imu/fake_bmi088.c
    ${REPO}/application/gimbal_dual/gimbal_imu.c ${REPO}/application/runtime/runtime_events.c)
target_include_directories(dual_imu_application PRIVATE ${REPO}/application/gimbal_dual ${REPO}/bsp/imu_port
    ${REPO}/application/runtime ${REPO}/bsp/control_platform)
feature_test(dual_imu_raw dual_imu_application BENCH_ENABLE_ATTITUDE=0)
feature_test(dual_imu_off dual_imu_application BENCH_ENABLE_IMU=0)

control_test(dual_usb_diagnostics ${REPO}/tests/diagnostics/test_dual_diagnostics.c
    ${REPO}/application/gimbal_dual/gimbal_parameters.c
    ${REPO}/application/gimbal_dual/record_diagnostics.c
    ${REPO}/application/gimbal_dual/dual_diagnostics.c ${REPO}/application/gimbal_dual/hardware_config.c
    ${REPO}/application/diagnostics/diagnostics.c ${REPO}/application/runtime/runtime_events.c)
target_include_directories(dual_usb_diagnostics PRIVATE ${REPO}/application ${REPO}/application/gimbal_dual
    ${REPO}/application/diagnostics ${REPO}/application/runtime ${REPO}/bsp/dual_gimbal_port
    ${REPO}/bsp/control_platform ${REPO}/bsp/board_status ${REPO}/bsp/usb_console_port)
target_compile_definitions(dual_usb_diagnostics PRIVATE ROBOT_GIMBAL_OBSERVE)
feature_test(dual_usb_disabled_modules dual_usb_diagnostics ROBOT_GIMBAL_OBSERVE
    BENCH_ENABLE_YAW=0 BENCH_ENABLE_PITCH=0 BENCH_ENABLE_REMOTE=0 BENCH_ENABLE_VISION=0
    BENCH_ENABLE_IMU=0 BENCH_ENABLE_BOARD_DIAGNOSTICS=0)
feature_test(dual_usb_off dual_usb_diagnostics ROBOT_GIMBAL_OBSERVE BENCH_ENABLE_USB=0)
set(lqr_dir "${REPO}/module/gimbal_lqr_eso")
add_library(gimbal_lqr_core STATIC ${lqr_dir}/src/yaw_controller.c ${lqr_dir}/src/gimbal_controller.c)
target_include_directories(gimbal_lqr_core PUBLIC ${lqr_dir}/include)
target_compile_options(gimbal_lqr_core PRIVATE -Wall -Wextra -Werror -pedantic)
target_link_libraries(gimbal_lqr_core PUBLIC m)
add_library(gimbal_lqr_replay STATIC ${REPO}/application/gimbal_dual/lqr_replay.c)
target_include_directories(gimbal_lqr_replay PRIVATE ${lqr_dir}/variants)
target_compile_options(gimbal_lqr_replay PRIVATE -Wall -Wextra -Werror -pedantic)
target_link_libraries(gimbal_lqr_replay PRIVATE gimbal_lqr_core)
foreach(target dual_usb_diagnostics dual_usb_disabled_modules dual_imu_application)
    target_link_libraries(${target} PRIVATE gimbal_lqr_replay)
    target_compile_definitions(${target} PRIVATE GIMBAL_LQR_REPLAY_BUILT=1)
endforeach()

set(lqr_tests "${REPO}/tests/gimbal_dual/lqr_eso")
foreach(suite yaw_controller gimbal_controller multiaxis)
    add_executable(lqr_${suite} ${lqr_tests}/test_${suite}.c)
    target_include_directories(lqr_${suite} PRIVATE ${lqr_dir}/variants)
    target_link_libraries(lqr_${suite} PRIVATE gimbal_lqr_core)
    target_compile_options(lqr_${suite} PRIVATE -Wall -Wextra -Werror -pedantic -UNDEBUG)
    add_test(NAME lqr_${suite} COMMAND lqr_${suite})
endforeach()
target_sources(lqr_multiaxis PRIVATE ${lqr_tests}/gimbal_coordinates.c)

add_executable(virtual_lqr_camera ${REPO}/tests/virtual_gimbal/test_lqr_camera.c)
target_include_directories(virtual_lqr_camera PRIVATE ${lqr_dir}/variants)
target_link_libraries(virtual_lqr_camera PRIVATE gimbal_lqr_core)
target_compile_options(virtual_lqr_camera PRIVATE -Wall -Wextra -Werror -pedantic -UNDEBUG)
add_test(NAME virtual_lqr_camera COMMAND virtual_lqr_camera)

add_test(NAME usb_capture COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/diagnostics/test_usb_capture.py)

control_test(imu_reference_mount ${REPO}/tests/imu/test_reference_mount.c)
target_include_directories(imu_reference_mount PRIVATE ${REPO}/application/gimbal_dual)

control_test(parameter_link ${REPO}/tests/parameter_link/test_parameter_link.c)
add_executable(parameter_link_fixture ${REPO}/tests/parameter_link/fixture.c)
target_link_libraries(parameter_link_fixture PRIVATE portable_control)
add_executable(tuning_runner ${REPO}/tests/wavelab/tuning_runner.c ${REPO}/module/algorithm/controller.c)
target_include_directories(tuning_runner PRIVATE ${REPO}/tests/friction_bench/stubs ${REPO}/module/algorithm)
target_link_libraries(tuning_runner PRIVATE portable_control)
target_compile_options(tuning_runner PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME wavelab_autotune COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/wavelab/test_autotune.py $<TARGET_FILE:tuning_runner>)
add_test(NAME wavelab_parameters COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/wavelab/test_parameters.py)
add_test(NAME wavelab_c_protocol COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/wavelab/test_c_protocol.py $<TARGET_FILE:parameter_link_fixture>)
add_test(NAME wavelab_export COMMAND ${Python3_EXECUTABLE} ${REPO}/tests/wavelab/test_export.py)
set_tests_properties(wavelab_export PROPERTIES ENVIRONMENT "FRICTION_FORMATTER=$<TARGET_FILE:friction_usb_log>")

# Catch orphaned C test fixtures when editing the manifest. Do not auto-register
# them: their dependencies, feature variants and CTest commands remain explicit.
file(GLOB_RECURSE test_sources CONFIGURE_DEPENDS "${REPO}/tests/test_*.c")
get_property(host_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
set(compiled_sources)
foreach(target IN LISTS host_targets)
    get_target_property(sources ${target} SOURCES)
    list(APPEND compiled_sources ${sources})
endforeach()
foreach(source IN LISTS test_sources)
    if(NOT source IN_LIST compiled_sources)
        message(FATAL_ERROR "Host test source has no build target: ${source}")
    endif()
endforeach()

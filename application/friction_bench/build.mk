# The bench owns this source manifest; no legacy robot business is linked.
C_DEFS += -DROBOT_FRICTION_BENCH -DGIMBAL_IMU_MOUNTING_CONFIRMED=1
C_SOURCES := $(filter-out application/% module/%,$(C_SOURCES))
C_SOURCES += \
    module/friction_recorder/friction_recorder.c \
    application/friction_bench/friction_record_diagnostics.c \
    bsp/friction_remote_port/friction_remote_port.c \
    module/dbus_input/dbus_input.c \
    application/robot_cmd/friction_remote.c \
    application/robot_cmd/dual_remote.c \
    application/friction_bench/friction_remote_bench.c \
    bsp/control_platform/control_platform.c \
    module/motor/DJImotor/dji_motor.c \
    module/motor/dji_speed_group/dji_speed_group.c \
    module/algorithm/controller.c \
    module/speed_ready/speed_ready.c \
    module/vofa/vofa.c \
    module/parameter_store/parameter_store.c \
    application/parameters/friction_profile.c \
    application/parameters/friction_profile_service.c \
    application/friction_bench/friction.c \
    application/friction_bench/friction_control.c \
    application/friction_bench/friction_guard.c \
    application/friction_bench/friction_monitor.c \
    application/friction_bench/friction_debug.c \
    application/friction_bench/friction_debug_port.c \
    application/friction_bench/friction_diagnostics.c \
    application/friction_bench/friction_status_text.c \
    application/friction_bench/friction_usb_command.c \
    application/friction_bench/friction_log_stats.c \
    application/friction_bench/friction_usb_log.c \
    application/friction_bench/feeder_bench.c \
    module/feeder_drive/feeder_drive.c \
    module/feeder_control/feeder_control.c \
    module/fire_permission/fire_permission.c \
    module/dm_mit_drive/dm_mit_drive.c \
    module/dm_mit/dm_mit.c \
    module/ht_fdcan/ht_fdcan.c \
    module/ht_fdcan/ht_fdcan_drive.c \
    module/can2_handover/can2_handover.c \
    module/dge_vision/dge_vision.c \
    bsp/uart7_vision_port/uart7_vision_port.c \
    bsp/usb_vision_port/usb_vision_port.c \
    module/yaw_velocity_cascade/yaw_velocity_cascade.c \
    module/host_track/host_track.c \
    module/referee/crc_ref.c \
    bsp/feeder_port/feeder_port.c \
    bsp/gimbal_bench_port/gimbal_bench_port.c \
    bsp/imu_port/imu_port.c \
    module/bmi088_sensor/bmi088_sensor.c \
    module/attitude/attitude.c \
    module/imu_pipeline/imu_pipeline.c \
    application/gimbal_control/dual_gimbal.c \
    application/gimbal_dual/dual_runtime.c \
    application/gimbal_dual/gimbal_imu.c \
    application/friction_bench/gimbal_bench.c \
    application/friction_bench/vision_bench.c \
    application/friction_bench/gimbal_tune_core.c \
    application/friction_bench/yaw_recorder.c \
    application/friction_bench/yaw_trial.c \
    application/friction_bench/pitch_aim_core.c \
    application/friction_bench/pitch_aim.c \
    application/friction_bench/shot_event_log.c \
    application/friction_bench/fire_telemetry.c \
    application/friction_bench/hardware_health_core.c \
    application/friction_bench/hardware_health.c \
    application/friction_bench/motor_telemetry_core.c \
    application/friction_bench/motor_telemetry.c \
    bsp/pitch_port/pitch_port.c \
    module/gimbal_trajectory/gimbal_trajectory.c \
    module/gimbal_lqr_eso/src/yaw_controller.c \
    module/gimbal_lqr_eso/src/gimbal_controller.c \
    module/gimbal_lqr_eso/src/gimbal_coordinates.c \
    bsp/bt_console_port/bt_console_port.c
C_INCLUDES += -Ibsp/control_platform -Imodule/motor/dji_speed_group -Imodule/speed_ready -Imodule/vofa
C_INCLUDES += -Imodule/friction_recorder -Ibsp/bt_console_port
C_INCLUDES += -Imodule/parameter_store -Iapplication/parameters
C_INCLUDES += -Ibsp/friction_remote_port -Imodule/dbus_input -Iapplication/robot_cmd
C_INCLUDES += -Ibsp/feeder_port -Imodule/feeder_drive -Imodule/feeder_control -Imodule/fire_permission
C_INCLUDES += -Ibsp/pitch_port -Ibsp/gimbal_bench_port -Ibsp/imu_port
C_INCLUDES += -Iapplication/gimbal_dual -Iapplication/gimbal_control
C_INCLUDES += -Imodule/imu_sample -Imodule/bmi088_sensor -Imodule/attitude -Imodule/imu_pipeline
C_INCLUDES += -Imodule/ht_fdcan -Imodule/can2_handover -Imodule/dge_vision -Ibsp/uart7_vision_port -Ibsp/usb_vision_port -Imodule/yaw_velocity_cascade -Imodule/host_track -Imodule/referee
C_INCLUDES += -Imodule/gimbal_trajectory -Imodule/gimbal_lqr_eso/include -Imodule/gimbal_lqr_eso/variants
C_INCLUDES += -Imodule/dm_mit -Imodule/dm_mit_drive
include application/diagnostics/build.mk

C_SOURCES += application/friction_bench/friction_parameters.c

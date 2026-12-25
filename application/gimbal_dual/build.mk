# Dual runtime is the only actuator owner; no legacy motor/vision/INS tasks.
C_DEFS += -DROBOT_GIMBAL_DUAL
ifdef BENCH_ENABLE_HOST_TRACK
C_DEFS += -DBENCH_ENABLE_HOST_TRACK=$(BENCH_ENABLE_HOST_TRACK)
endif
C_SOURCES := $(filter-out application/% module/% bsp/%,$(C_SOURCES))
C_SOURCES += \
    module/control_recorder/control_recorder.c application/gimbal_dual/record_diagnostics.c \
    bsp/dwt/bsp_dwt.c bsp/log/bsp_log.c bsp/control_platform/control_platform.c \
    bsp/dual_gimbal_port/dual_gimbal_port.c bsp/imu_port/imu_port.c \
    bsp/bt_console_port/bt_console_port.c \
    module/bmi088_sensor/bmi088_sensor.c module/attitude/attitude.c module/imu_pipeline/imu_pipeline.c \
    module/dbus_input/dbus_input.c module/dm_mit/dm_mit.c module/dm_mit_drive/dm_mit_drive.c \
    module/ht_fdcan/ht_fdcan.c module/ht_fdcan/ht_fdcan_drive.c \
    module/yaw_velocity_cascade/yaw_velocity_cascade.c \
    module/gimbal_trajectory/gimbal_trajectory.c \
    module/host_track/host_track.c module/referee/crc_ref.c \
    application/gimbal_control/dual_gimbal.c \
    application/robot_cmd/dual_remote.c \
    application/gimbal_dual/dual_runtime.c application/gimbal_dual/hardware_config.c \
    application/gimbal_dual/gimbal.c application/gimbal_dual/dual_diagnostics.c \
    application/gimbal_dual/gimbal_imu.c
C_INCLUDES := -Iapplication/gimbal_dual $(C_INCLUDES)
C_INCLUDES += -Iapplication/gimbal_control -Iapplication/robot_cmd
C_INCLUDES += -Imodule/control_recorder
C_INCLUDES += \
    -Ibsp/control_platform -Ibsp/dual_gimbal_port -Ibsp/imu_port -Ibsp/bt_console_port \
    -Imodule/imu_sample -Imodule/bmi088_sensor -Imodule/attitude -Imodule/imu_pipeline -Imodule/dbus_input \
    -Imodule/dm_mit -Imodule/dm_mit_drive -Imodule/ht_fdcan -Imodule/yaw_velocity_cascade -Imodule/gimbal_trajectory \
    -Imodule/host_track -Imodule/referee
include application/diagnostics/build.mk

C_SOURCES += application/gimbal_dual/gimbal_parameters.c

# Shared control math for the 2 ms task and USB diagnostic replay.
gimbal_lqr_dir := module/gimbal_lqr_eso
C_SOURCES += application/gimbal_dual/lqr_replay.c $(gimbal_lqr_dir)/src/yaw_controller.c $(gimbal_lqr_dir)/src/gimbal_controller.c
C_SOURCES += $(gimbal_lqr_dir)/src/gimbal_coordinates.c
C_INCLUDES += -I$(gimbal_lqr_dir)/include -I$(gimbal_lqr_dir)/variants
C_DEFS += -DGIMBAL_LQR_REPLAY_BUILT=1

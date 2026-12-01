# Dual runtime is the only actuator owner; no legacy motor/vision/INS tasks.
C_DEFS += -DROBOT_GIMBAL_DUAL
C_SOURCES := $(filter-out application/% module/% bsp/%,$(C_SOURCES))
C_SOURCES += \
    module/control_recorder/control_recorder.c application/gimbal_dual/record_diagnostics.c \
    bsp/dwt/bsp_dwt.c bsp/log/bsp_log.c bsp/control_platform/control_platform.c \
    bsp/dual_gimbal_port/dual_gimbal_port.c bsp/imu_port/imu_port.c \
    module/bmi088_sensor/bmi088_sensor.c module/attitude/attitude.c module/imu_pipeline/imu_pipeline.c \
    module/dbus_input/dbus_input.c module/dm_mit/dm_mit.c module/dm_mit_drive/dm_mit_drive.c \
    module/gimbal_servo/gimbal_servo.c module/gimbal_trajectory/gimbal_trajectory.c \
    module/master_machine/vision_protocol_26.c module/referee/crc_ref.c \
    application/gimbal_control/dual_gimbal.c \
    application/robot_cmd/dual_remote.c application/robot_cmd/gimbal_vision.c \
    application/gimbal_dual/dual_runtime.c application/gimbal_dual/hardware_config.c \
    application/gimbal_dual/gimbal.c application/gimbal_dual/dual_diagnostics.c \
    application/gimbal_dual/gimbal_imu.c
C_INCLUDES := -Iapplication/gimbal_dual $(C_INCLUDES)
C_INCLUDES += -Iapplication/gimbal_control -Iapplication/robot_cmd
C_INCLUDES += -Imodule/control_recorder
C_INCLUDES += \
    -Ibsp/control_platform -Ibsp/dual_gimbal_port -Ibsp/imu_port \
    -Imodule/imu_sample -Imodule/bmi088_sensor -Imodule/attitude -Imodule/imu_pipeline -Imodule/dbus_input \
    -Imodule/dm_mit -Imodule/dm_mit_drive -Imodule/gimbal_servo -Imodule/gimbal_trajectory \
    -Imodule/master_machine -Imodule/referee
include application/diagnostics/build.mk

C_SOURCES += application/gimbal_dual/gimbal_parameters.c

# The observe-only USB replay uses the same checkout as the native simulation.
ifeq ($(ROBOT),gimbal_observe)
GIMBAL_LQR_ESO_DIR ?= ../gimbal-lqr-eso
ifneq ($(wildcard $(GIMBAL_LQR_ESO_DIR)/src/yaw_controller.c),)
vpath yaw_controller.c $(GIMBAL_LQR_ESO_DIR)/src
vpath gimbal_controller.c $(GIMBAL_LQR_ESO_DIR)/src
C_SOURCES += application/gimbal_dual/lqr_replay.c yaw_controller.c gimbal_controller.c
C_INCLUDES += -I$(GIMBAL_LQR_ESO_DIR)/variants
# The reference checkout also provides an unrelated dm_mit.h. Keep its API local.
$(addprefix $(BUILD_DIR)/,application/gimbal_dual/lqr_replay.o yaw_controller.o gimbal_controller.o): private CFLAGS += -I$(GIMBAL_LQR_ESO_DIR)/include
C_DEFS += -DGIMBAL_LQR_REPLAY_BUILT=1
else
$(warning Gimbal USB lqr replay unavailable: set GIMBAL_LQR_ESO_DIR to the gimbal-lqr-eso checkout)
endif
endif

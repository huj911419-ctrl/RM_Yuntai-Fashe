#ifndef GIMBAL_DUAL_CONFIG_H
#define GIMBAL_DUAL_CONFIG_H

/* Build-time authorization for this physical camera mount. Verify CAN IDs,
 * joint travel, encoder zero, direction, transmission, torque budgets and
 * the BMI088 axis map before setting to 1. */
#ifndef GIMBAL_ENABLE_MOTOR_OUTPUT
#define GIMBAL_ENABLE_MOTOR_OUTPUT 0
#endif
#if GIMBAL_ENABLE_MOTOR_OUTPUT != 0 && GIMBAL_ENABLE_MOTOR_OUTPUT != 1
#error "GIMBAL_ENABLE_MOTOR_OUTPUT must be 0 or 1"
#endif
#ifndef GIMBAL_DIRECT_MANUAL_ARM
#define GIMBAL_DIRECT_MANUAL_ARM            0
#endif

#include <stdint.h>
#include "dual_gimbal_types.h"

/* Yaw control mode: C2 velocity cascade (0x1C) on HighTorque S2 HTDW-5036-02-CNE.
 * CAN2 extended IDs on classic CAN. Output and commissioning gates default to off. */
#ifndef GIMBAL_YAW_CONTROL_MODE
#define GIMBAL_YAW_CONTROL_MODE             GIMBAL_YAW_CTRL_VELOCITY_CASCADE
#endif

#define GIMBAL_YAW_HT_MOTOR_ID              1U
#define GIMBAL_YAW_HT_MODEL                 "5036_02"

/* Fixed-base DT7 profile E, YREC 31/32, confirmed at GTUNE rev 69.
 * Keep the joystick curve and both trajectory limits with the measured gains. */
#define GIMBAL_REMOTE_DEADBAND              0.06f
#define GIMBAL_REMOTE_EXPO                  0.35f
#define GIMBAL_YAW_RATE_RAD_S               4.5f
#define GIMBAL_YAW_ACCEL_RAD_S2             30.0f
#define GIMBAL_YAW_DECEL_RAD_S2             30.0f
#define GIMBAL_PITCH_RATE_RAD_S             2.2f
#define GIMBAL_PITCH_ACCEL_RAD_S2           18.0f
#define GIMBAL_PITCH_DECEL_RAD_S2           30.0f

#define GIMBAL_YAW_VEL_KP_OUT_S             7.5f
#define GIMBAL_YAW_VEL_KI_OUT_S2            0.0f
#define GIMBAL_YAW_VEL_LIMIT_RAD_S          5.2359878f /* 50 rpm rated baseline */
#define GIMBAL_YAW_VEL_SLEW_RAD_S2          95.0f
#define GIMBAL_YAW_VEL_BASE_LPF_TAU_S       0.0f
#define GIMBAL_YAW_VEL_NOTCH_FREQ_HZ        2.10f
#define GIMBAL_YAW_VEL_NOTCH_Z_NUM          0.24f
#define GIMBAL_YAW_VEL_NOTCH_Z_DEN          1.05f
#define GIMBAL_YAW_VEL_ACCEL_FF_S           0.045f
#define GIMBAL_YAW_VEL_REF_LPF_TAU_S        0.085f
/* Independent replay candidates. Keep both off to reproduce E. */
#ifndef GIMBAL_YAW_WINDOW_BRAKING
#define GIMBAL_YAW_WINDOW_BRAKING           0
#endif
#ifndef GIMBAL_YAW_SHAPE_ACCEL_FF
#define GIMBAL_YAW_SHAPE_ACCEL_FF           0
#endif
#define GIMBAL_YAW_HT_TORQUE_LIMIT_NM       5.5f       /* Verified Flash limit (rated 6.0 Nm) */
#define GIMBAL_YAW_HT_TIMEOUT_MS            100U       /* Verified Flash comm timeout */
#define GIMBAL_YAW_HT_DIRECTION             1
#define GIMBAL_YAW_HT_TRANSMISSION          1.0f
#ifndef GIMBAL_YAW_HT_PROTOCOL_CONFIRMED
#define GIMBAL_YAW_HT_PROTOCOL_CONFIRMED    0
#endif
#ifndef GIMBAL_YAW_HT_ENCODER_CONFIRMED
#define GIMBAL_YAW_HT_ENCODER_CONFIRMED     0
#endif
#define GIMBAL_YAW_HT_CLASSIC_CAN           1

/* Pitch: DM4310 on CAN2. Limits are joint angles relative to encoder zero. */
#ifndef GIMBAL_PITCH_ESC_ID
#define GIMBAL_PITCH_ESC_ID             0x04U
#endif
#ifndef GIMBAL_PITCH_MASTER_ID
#define GIMBAL_PITCH_MASTER_ID          0x54U
#endif
#ifndef GIMBAL_PITCH_MIN_RAD
#define GIMBAL_PITCH_MIN_RAD            -1.12f
#endif
#ifndef GIMBAL_PITCH_MAX_RAD
#define GIMBAL_PITCH_MAX_RAD            0.75f
#endif
#define GIMBAL_PITCH_MARGIN_RAD         0.09f
#define GIMBAL_PITCH_MIT_PMAX_RAD       3.14f
#define GIMBAL_PITCH_MIT_VMAX_RAD_S     30.0f
#define GIMBAL_PITCH_MIT_TMAX_NM        10.0f
#define GIMBAL_PITCH_DIRECTION          1
#define GIMBAL_PITCH_TRANSMISSION       1.0f
#define GIMBAL_PITCH_ZERO_MOTOR_RAD     0.326f
#define GIMBAL_PITCH_WRAP_MOTOR_RAD     6.28f
#define GIMBAL_PITCH_MOTOR_LIMIT_NM     4.0f
#define GIMBAL_PITCH_JOINT_LIMIT_NM     4.0f
#define GIMBAL_PITCH_TEMPERATURE_C      60.0f
#define GIMBAL_PITCH_GRAVITY_COS_NM     1.334f
#define GIMBAL_PITCH_GRAVITY_SIN_NM     0.091f
#define GIMBAL_PITCH_ESO_GAIN           0.0f /* Observe-only during initial IMU bring-up. */

/* Yaw template. Enter the installed motor's three MIT wire scales here.
 * Pitch-only builds ignore all Yaw motor and controller parameters. */
#ifndef GIMBAL_YAW_ESC_ID
#define GIMBAL_YAW_ESC_ID               UINT16_MAX
#endif
#ifndef GIMBAL_YAW_MASTER_ID
#define GIMBAL_YAW_MASTER_ID            UINT16_MAX
#endif
#ifndef GIMBAL_YAW_MIN_RAD
#define GIMBAL_YAW_MIN_RAD              0.0f
#endif
#ifndef GIMBAL_YAW_MAX_RAD
#define GIMBAL_YAW_MAX_RAD              0.0f
#endif
#define GIMBAL_YAW_MARGIN_RAD           0.03f
#define GIMBAL_YAW_MIT_PMAX_RAD         0.0f
#define GIMBAL_YAW_MIT_VMAX_RAD_S       0.0f
#define GIMBAL_YAW_MIT_TMAX_NM          0.0f
#define GIMBAL_YAW_DIRECTION            1
#define GIMBAL_YAW_TRANSMISSION         1.0f
#define GIMBAL_YAW_ZERO_MOTOR_RAD       0.0f
#define GIMBAL_YAW_WRAP_MOTOR_RAD       0.0f
#define GIMBAL_YAW_MOTOR_LIMIT_NM       0.3f
#define GIMBAL_YAW_JOINT_LIMIT_NM       0.3f
#define GIMBAL_YAW_TEMPERATURE_C        60.0f

/* Measured Pitch plant and controller in joint coordinates. */
#define GIMBAL_PITCH_INERTIA_KG_M2      0.023f
#define GIMBAL_PITCH_DAMPING_NM_S_RAD   0.060f
#define GIMBAL_PITCH_COULOMB_NM         0.076f
#define GIMBAL_PITCH_TORQUE_SLEW_NM_S   180.0f
#define GIMBAL_PITCH_K_POSITION         45.0f
#define GIMBAL_PITCH_K_VELOCITY         1.55f
#define GIMBAL_PITCH_K_INTEGRAL         6.0f
#define GIMBAL_PITCH_VEL_ERROR_TAU_S    0.0f

/* Only used by the alternative MIT Yaw controller. */
#define GIMBAL_YAW_INERTIA_KG_M2        0.02f
#define GIMBAL_YAW_DAMPING_NM_S_RAD     0.02f
#define GIMBAL_YAW_K_POSITION           1.0f
#define GIMBAL_YAW_K_VELOCITY           0.15f
#define GIMBAL_YAW_K_INTEGRAL           0.0f

#endif

#ifndef GIMBAL_DUAL_CONFIG_H
#define GIMBAL_DUAL_CONFIG_H

/* Build-time authorization for this physical camera mount. Fill the selected
 * axes' CAN IDs and measured joint travel below. Check encoder zero, direction,
 * transmission, torque budgets and the BMI088 axis map before setting to 1. */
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
 * Physical CAN2 FD commissioning gates remain 0 until coexistence & zero are verified. */
#ifndef GIMBAL_YAW_CONTROL_MODE
#define GIMBAL_YAW_CONTROL_MODE             GIMBAL_YAW_CTRL_VELOCITY_CASCADE
#endif

#define GIMBAL_YAW_HT_MOTOR_ID              1U
#define GIMBAL_YAW_HT_MODEL                 "5036_02"
#define GIMBAL_YAW_VEL_KP_OUT_S             4.5f
#define GIMBAL_YAW_VEL_LIMIT_RAD_S          5.2359878f /* 50 rpm rated baseline */
#define GIMBAL_YAW_VEL_SLEW_RAD_S2          15.0f
#define GIMBAL_YAW_VEL_BASE_LPF_TAU_S       0.0f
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

/* Pitch: DM4310 (CAN2 ESC_ID=0x04, MASTER_ID=0x54).
 * 2026-12-03/25 verified registers & travel: PMAX=3.14, VMAX=30, TMAX=10,
 * zero=0.326 rad, lower resting stop measured down to -0.694 rad (soft -0.71, hard -0.76),
 * upper limit +0.784 rad, gravity ~1.18 Nm. */
#ifndef GIMBAL_PITCH_ESC_ID
#define GIMBAL_PITCH_ESC_ID             0x04U
#endif
#ifndef GIMBAL_PITCH_MASTER_ID
#define GIMBAL_PITCH_MASTER_ID          0x54U
#endif
#ifndef GIMBAL_PITCH_MIN_RAD
#define GIMBAL_PITCH_MIN_RAD            -0.76f
#endif
#ifndef GIMBAL_PITCH_MAX_RAD
#define GIMBAL_PITCH_MAX_RAD            0.78f
#endif
#define GIMBAL_PITCH_MARGIN_RAD         0.05f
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
#define GIMBAL_PITCH_GRAVITY_COS_NM     1.18f
#define GIMBAL_PITCH_GRAVITY_SIN_NM     0.0f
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

/* Bench starting values for a direct drive. Identify each camera/load in
 * joint coordinates. Inertial angle bounds are independent of joint travel. */
#define GIMBAL_PITCH_INERTIA_KG_M2      0.02f
#define GIMBAL_PITCH_DAMPING_NM_S_RAD   0.02f
#define GIMBAL_PITCH_K_POSITION         12.0f
#define GIMBAL_PITCH_K_VELOCITY         0.60f
#define GIMBAL_PITCH_K_INTEGRAL         0.0f
#define GIMBAL_YAW_INERTIA_KG_M2        0.02f
#define GIMBAL_YAW_DAMPING_NM_S_RAD     0.02f
#define GIMBAL_YAW_K_POSITION           1.0f
#define GIMBAL_YAW_K_VELOCITY           0.15f
#define GIMBAL_YAW_K_INTEGRAL           0.0f

#endif

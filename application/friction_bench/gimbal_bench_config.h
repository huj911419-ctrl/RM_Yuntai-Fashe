#ifndef GIMBAL_BENCH_CONFIG_H
#define GIMBAL_BENCH_CONFIG_H

/* Merged friction_bench + dual-axis gimbal configuration (Classic 1 Mbps).
 * Bus layout:
 *   CAN1: 3x M3508 friction wheels (ID1/2/3) + Feeder DM4310 (0x00/0x10)
 *   CAN2: Pitch DM4310 (0x04/0x54) + Yaw HT5036 (ID=1 ext)
 * DT7 layout:
 *   S1/S2: 6-gear friction wheel speed
 *   Wheel: feeder single / continuous jog
 *   Right stick (CH0/CH1): direct dual-axis gimbal manual control (auto-arms on boot)
 */
#ifndef GIMBAL_BENCH_ENABLE_OUTPUT
#define GIMBAL_BENCH_ENABLE_OUTPUT              1
#endif
#ifndef GIMBAL_BENCH_YAW_HT_PROTOCOL_CONFIRMED
#define GIMBAL_BENCH_YAW_HT_PROTOCOL_CONFIRMED  1
#endif
#ifndef GIMBAL_BENCH_YAW_HT_ENCODER_CONFIRMED
#define GIMBAL_BENCH_YAW_HT_ENCODER_CONFIRMED   1
#endif
#ifndef GIMBAL_BENCH_DIRECT_MANUAL_ARM
#define GIMBAL_BENCH_DIRECT_MANUAL_ARM          1
#endif
#ifndef GIMBAL_BENCH_AUTO_REARM
#define GIMBAL_BENCH_AUTO_REARM                 1
#endif
#ifndef GIMBAL_BENCH_ALLOW_RC_FREE_VISION
#define GIMBAL_BENCH_ALLOW_RC_FREE_VISION       1
#endif
#ifndef GIMBAL_BENCH_BOOT_LEVEL_PITCH
#define GIMBAL_BENCH_BOOT_LEVEL_PITCH           1
#endif
#ifndef GIMBAL_BENCH_YAW_HALF_SPAN_RAD
#define GIMBAL_BENCH_YAW_HALF_SPAN_RAD          1.0471976f
#endif
#ifndef GIMBAL_BENCH_YAW_EXTERNAL_ONLY
#define GIMBAL_BENCH_YAW_EXTERNAL_ONLY          0
#endif
#ifndef GIMBAL_BENCH_ENABLE_CAN2_HANDOVER
#define GIMBAL_BENCH_ENABLE_CAN2_HANDOVER       0
#endif
#ifndef GIMBAL_BENCH_HANDOVER_MANUAL_TRIGGER
#define GIMBAL_BENCH_HANDOVER_MANUAL_TRIGGER    1
#endif
#ifndef GIMBAL_BENCH_HANDOVER_DIRECT_TAKEOVER
#define GIMBAL_BENCH_HANDOVER_DIRECT_TAKEOVER   1
#endif
#define GIMBAL_BENCH_HANDOVER_WHEEL_HIGH        0.70f
#define GIMBAL_BENCH_HANDOVER_WHEEL_DEBOUNCE_MS 30U
#define GIMBAL_BENCH_HANDOVER_INIT_DELAY_MS     200U
#define GIMBAL_BENCH_HANDOVER_TX_PERIOD_MS      50U
#define GIMBAL_BENCH_HANDOVER_SETTLE_QUIET_MS   40U
#define GIMBAL_BENCH_HANDOVER_SETTLE_MAX_MS     500U

#define GIMBAL_BENCH_PERIOD_MS                  2U

/* Pitch: DM4310 (CAN2 ESC_ID=0x04, MASTER_ID=0x54, 1:1 direct drive).
 * Limits match full barrel assembly droop (-0.873 rad rest, soft [-0.90, +0.78]). */
#define GIMBAL_BENCH_PITCH_ESC_ID               0x04U
#define GIMBAL_BENCH_PITCH_MASTER_ID            0x54U
#define GIMBAL_BENCH_PITCH_MIT_PMAX_RAD         3.14f
#define GIMBAL_BENCH_PITCH_MIT_VMAX_RAD_S       30.0f
#define GIMBAL_BENCH_PITCH_MIT_TMAX_NM          10.0f
#define GIMBAL_BENCH_PITCH_DIRECTION            1
#define GIMBAL_BENCH_PITCH_TRANSMISSION         1.0f
#define GIMBAL_BENCH_PITCH_ZERO_MOTOR_RAD       0.326f
#define GIMBAL_BENCH_PITCH_WRAP_MOTOR_RAD       6.28f
#define GIMBAL_BENCH_PITCH_MIN_RAD              -100.0f
#define GIMBAL_BENCH_PITCH_MAX_RAD              100.0f
#define GIMBAL_BENCH_PITCH_MARGIN_RAD           0.09f
#define GIMBAL_BENCH_PITCH_TORQUE_LIMIT_NM      4.0f
#define GIMBAL_BENCH_PITCH_TORQUE_SLEW_NM_S     180.0f
#define GIMBAL_BENCH_PITCH_TEMPERATURE_C        60.0f
#define GIMBAL_BENCH_PITCH_GRAVITY_COS_NM       1.955f
#define GIMBAL_BENCH_PITCH_GRAVITY_SIN_NM       -0.094f
#define GIMBAL_BENCH_PITCH_INERTIA_KG_M2        0.033f
#define GIMBAL_BENCH_PITCH_DAMPING_NM_S_RAD     0.030f
#define GIMBAL_BENCH_PITCH_COULOMB_NM           0.095f
#define GIMBAL_BENCH_PITCH_K_POSITION           55.0f
#define GIMBAL_BENCH_PITCH_K_VELOCITY           1.95f
#define GIMBAL_BENCH_PITCH_K_INTEGRAL           8.0f
#define GIMBAL_BENCH_PITCH_ESO_GAIN             0.0f
#define GIMBAL_BENCH_PITCH_MAX_RATE_RAD_S       2.2f
#define GIMBAL_BENCH_PITCH_ACC_RAD_S2           18.0f
#define GIMBAL_BENCH_PITCH_DEC_RAD_S2           30.0f

/* Yaw: HighTorque S2 HTDW-5036-02-CNE (CAN2 Classic 1M Extended ID, motor_id=1). */
#define GIMBAL_BENCH_YAW_HT_MOTOR_ID            1U
#define GIMBAL_BENCH_YAW_HT_MODEL               "5036_02"
#define GIMBAL_BENCH_YAW_VEL_KP_OUT_S           7.5f
#define GIMBAL_BENCH_YAW_VEL_LIMIT_RAD_S        5.2359878f
#define GIMBAL_BENCH_YAW_VEL_SLEW_RAD_S2        95.0f
#define GIMBAL_BENCH_YAW_BASE_RATE_FF           0
#define GIMBAL_BENCH_YAW_NOTCH_FREQ_HZ          2.10f
#define GIMBAL_BENCH_YAW_NOTCH_Z_NUM            0.24f
#define GIMBAL_BENCH_YAW_NOTCH_Z_DEN            1.05f
#define GIMBAL_BENCH_YAW_ACCEL_FF_S             0.045f
#define GIMBAL_BENCH_YAW_REF_LPF_TAU_S          0.085f
#define GIMBAL_BENCH_YAW_KI_OUT_S2              0.0f
#define GIMBAL_BENCH_YAW_HT_TORQUE_LIMIT_NM     5.5f
#define GIMBAL_BENCH_YAW_HT_TIMEOUT_MS          100U
#define GIMBAL_BENCH_YAW_HT_DIRECTION           1
#define GIMBAL_BENCH_YAW_HT_TRANSMISSION        1.0f
#define GIMBAL_BENCH_YAW_MAX_RATE_RAD_S         4.5f
#define GIMBAL_BENCH_YAW_ACC_RAD_S2             30.0f
#define GIMBAL_BENCH_YAW_DEC_RAD_S2             30.0f

/* DT7 right stick mapping (CH0 left=+yaw CCW, CH1 up=+pitch). */
#define GIMBAL_BENCH_STICK_DEADBAND             0.06f
#define GIMBAL_BENCH_STICK_EXPO                 0.35f
#define GIMBAL_BENCH_REMOTE_TIMEOUT_MS          400U

#endif

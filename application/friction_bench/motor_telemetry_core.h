/** @file motor_telemetry_core.h
 *  @brief Portable real-time all-motor telemetry model and CSV formatters for the
 *         second Bluetooth console mode (bt mode motor/gimbal/pitch/yaw/fric/feeder).
 *         Pure C11: zero HAL/RTOS/BSP dependencies. */
#ifndef MOTOR_TELEMETRY_CORE_H
#define MOTOR_TELEMETRY_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MOTOR_TELEM_FRIC_COUNT 3U

typedef enum
{
    BT_TELEM_HW = 0,     /* 第一套蓝牙：中文硬件故障体检 */
    BT_TELEM_MOTOR = 1,  /* 第二套蓝牙：全电机实时总览 (MT1+MT2) */
    BT_TELEM_GIMBAL = 2, /* 第二套蓝牙：双轴云台实时 (MT2) */
    BT_TELEM_PITCH = 3,  /* 第二套蓝牙：Pitch 调参 (MTP) */
    BT_TELEM_YAW = 4,    /* 第二套蓝牙：Yaw 调参 (MTY) */
    BT_TELEM_FRIC = 5,   /* 第二套蓝牙：三摩擦轮调参 (MTF) */
    BT_TELEM_FEEDER = 6  /* 第二套蓝牙：拨弹盘+摩擦轮掉速 (MTD) */
} BtTelemetryMode_e;

typedef struct
{
    /* Remote snapshot */
    bool rc_online;
    uint8_t s1;
    uint8_t s2;
    float ch0;
    float ch1;
    float wheel;

    /* Friction wheels (3x M3508 on CAN1) */
    float fric_rpm[MOTOR_TELEM_FRIC_COUNT];
    float fric_target_rpm;
    int32_t fric_iq_raw[MOTOR_TELEM_FRIC_COUNT];
    uint8_t fric_sat_mask;
    uint8_t fric_temp_c[MOTOR_TELEM_FRIC_COUNT];
    uint8_t fric_online_mask;
    uint8_t fric_enabled_mask;
    uint8_t fric_ready_mask;
    uint32_t fric_fault;

    /* Feeder (DM4310 on CAN2 0x00/0x10) */
    uint8_t feeder_state;
    uint32_t feeder_fault;
    uint32_t feeder_indexes;
    float feeder_angle_rad;
    float feeder_rate_rad_s;
    float feeder_effort;
    float feeder_temp_c;
    bool feeder_prestage;
    bool feeder_jog;
    bool feeder_jog_rev;
    bool feeder_jog_jam;

    /* Dual-axis gimbal + IMU */
    uint8_t gimbal_en_mask;
    uint8_t gimbal_run_mask;
    uint32_t gimbal_fault;
    bool imu_ok;

    float pitch_ref_rad;
    float pitch_imu_rad;
    float pitch_err_rad;
    float pitch_mech_rad;
    float pitch_rate_rad_s;
    float pitch_torque_nm;
    float pitch_grav_nm;
    uint8_t pitch_temp_c;

    float yaw_ref_rad;
    float yaw_imu_rad;
    float yaw_err_rad;
    float yaw_mech_rad;
    float yaw_world_rate_rad_s;
    float yaw_joint_vel_rad_s;
    float yaw_base_rate_rad_s;
    float yaw_vcmd_rad_s;
    float yaw_torque_nm;
    uint8_t yaw_mode;
    uint8_t yaw_fault_code;
} MotorTelemSample_s;

typedef struct
{
    uint32_t samples;

    float fric_rpm_min[MOTOR_TELEM_FRIC_COUNT];
    int32_t fric_iq_abs_max[MOTOR_TELEM_FRIC_COUNT];
    uint32_t fric_sat_ms[MOTOR_TELEM_FRIC_COUNT];
    float fric_max_dip_rpm;

    float feeder_rate_abs_max;
    float feeder_eff_abs_max;

    float pitch_err_abs_max;
    float pitch_rate_abs_max;
    float pitch_trq_abs_max;

    float yaw_err_abs_max;
    float yaw_vcmd_abs_max;
    float yaw_trq_abs_max;
} MotorTelemWindow_s;

const char *MotorTelemModeName(BtTelemetryMode_e mode);
uint32_t MotorTelemDefaultPeriodMs(BtTelemetryMode_e mode);
uint32_t MotorTelemMinPeriodMs(BtTelemetryMode_e mode);
bool MotorTelemParseMode(const char *name, BtTelemetryMode_e *out_mode);

void MotorTelemWindowReset(MotorTelemWindow_s *win);
void MotorTelemWindowObserve(MotorTelemWindow_s *win, const MotorTelemSample_s *sample);

/** Single source of truth for CSV column names of each tag ("MT1", "MT2", "MTP", "MTY", "MTF", "MTD"). */
const char *MotorTelemColumnsForTag(const char *tag);

/** Format each compact fixed-point CSV line into buf (NUL-terminated).
 *  Returns number of characters written (excluding NUL), or 0 on invalid/truncated output. */
size_t MotorTelemFormatMT1(char *buf, size_t size, uint32_t seq, uint32_t now_ms,
                           const MotorTelemSample_s *s, const MotorTelemWindow_s *w);
size_t MotorTelemFormatMT2(char *buf, size_t size, uint32_t seq, uint32_t now_ms,
                           const MotorTelemSample_s *s, const MotorTelemWindow_s *w);
size_t MotorTelemFormatMTP(char *buf, size_t size, uint32_t seq, uint32_t now_ms,
                           const MotorTelemSample_s *s, const MotorTelemWindow_s *w);
size_t MotorTelemFormatMTY(char *buf, size_t size, uint32_t seq, uint32_t now_ms,
                           const MotorTelemSample_s *s, const MotorTelemWindow_s *w);
size_t MotorTelemFormatMTF(char *buf, size_t size, uint32_t seq, uint32_t now_ms,
                           const MotorTelemSample_s *s, const MotorTelemWindow_s *w);
size_t MotorTelemFormatMTD(char *buf, size_t size, uint32_t seq, uint32_t now_ms,
                           const MotorTelemSample_s *s, const MotorTelemWindow_s *w);

#endif /* MOTOR_TELEMETRY_CORE_H */

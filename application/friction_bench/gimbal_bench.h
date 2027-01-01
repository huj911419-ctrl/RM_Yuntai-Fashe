/** @file gimbal_bench.h
 * @brief Merged dual-axis gimbal integration owned by friction_bench's MotorTask. */
#ifndef GIMBAL_BENCH_H
#define GIMBAL_BENCH_H

#include "dual_runtime.h"
#include "can2_handover.h"
#include "gimbal_imu.h"
#include "gimbal_bench_port.h"
#include "text_console.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    DualRuntimeStatus_s runtime;
    GimbalImuStatus_s imu;
    GimbalBenchPortStats_s port;
    Can2Handover_s handover;
    bool initialized;
    bool port_ready;
    bool commissioned;
    bool boot_level_done;
    bool rc_free_active;
    bool yaw_soft_limit_active;
    double yaw_center_mech_rad;
} GimbalBenchStatus_s;

void GimbalBenchInit(void);
void GimbalBenchTask(uint32_t now_ms);
/** Stack-light calibration permission check for the independent 2 ms ImuTask. */
bool GimbalBenchCalibrationAllowed(void);
void GimbalBenchGetStatus(GimbalBenchStatus_s *out);
bool GimbalBenchAxesHealthy(uint32_t now_ms);
#if defined(BENCH_ENABLE_YAW_POS_LOCK_TEST) && BENCH_ENABLE_YAW_POS_LOCK_TEST
void GimbalBenchSetYawPosLock(bool enable);
bool GimbalBenchGetYawPosLock(void);
#endif
bool GimbalBenchConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms);

#endif

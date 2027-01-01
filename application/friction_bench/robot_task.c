#include "../bench_features.h"
#include "robot_task.h"
#include "friction.h"
#include "friction_debug.h"
#include "friction_config.h"
#include "friction_guard.h"
#include "friction_remote_bench.h"
#include "feeder_bench.h"
#include "gimbal_bench.h"
#include "gimbal_bench_config.h"
#include "vision_bench.h"
#include "pitch_aim.h"
#include "fire_telemetry.h"
#include "hardware_health.h"
#include "motor_telemetry.h"
#include "diagnostics.h"
#include "FreeRTOS.h"
#include "task.h"
#include "iwdg.h"
#include "bsp_log.h"
#include "SEGGER_RTT.h"
#include <stdlib.h>
#include <errno.h>
#include <ctype.h>
#include <string.h>

static void MotorTask(void *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    bool have_hal_tick = false;
    uint32_t last_hal_ms = 0U;
    static FrictionGuard_s friction_guard;
    static uint32_t prev_guard_fault;
    FrictionGuardInit(&friction_guard, HAL_GetTick());
    prev_guard_fault = 0U;
    for (;;)
    {
        if (have_hal_tick)
        {
            TickType_t spin_start = xTaskGetTickCount();
            while (HAL_GetTick() == last_hal_ms &&
                   (TickType_t)(xTaskGetTickCount() - spin_start) < pdMS_TO_TICKS(2U))
            {
            }
        }
        uint32_t tick_ms = HAL_GetTick();
        if (BENCH_FRICTION_ACTIVE)
        {
            FrictionRemoteBenchPoll(tick_ms);
        }
        if (BENCH_FRICTION_GIMBAL_ACTIVE)
        {
            GimbalBenchTask(tick_ms);
            if (GIMBAL_BENCH_STOP_FRICTION_ON_FAULT &&
                BENCH_FRICTION_ACTIVE &&
                !GimbalBenchAxesHealthy(tick_ms))
            {
                Friction_Telemetry_s ft;
                FrictionGetTelemetry(&ft);
                if (ft.command_source != FRICTION_SOURCE_NONE ||
                    ft.pending_mask_now != 0U ||
                    ft.status.enabled_mask != 0U)
                {
                    FrictionDisable();
                }
            }
        }
        else if (BENCH_FRICTION_PITCH_ACTIVE)
        {
            PitchAimTask();
        }
        if (BENCH_FRICTION_ACTIVE)
        {
            FrictionTask();
            Friction_Telemetry_s ft;
            FrictionGetTelemetry(&ft);
            uint8_t bad_wheel = 0U;
            uint32_t guard_fault = FrictionGuardStep(&friction_guard, &ft.status, ft.output, tick_ms, &bad_wheel);
            if (guard_fault != 0U)
            {
                if (ft.command_source != FRICTION_SOURCE_NONE ||
                    ft.pending_mask_now != 0U ||
                    ft.status.enabled_mask != 0U)
                {
                    FrictionDisable();
                }
                if (guard_fault != prev_guard_fault)
                {
                    LOGWARNING("[friction_guard] trip=0x%lx wheel=F%u -> STOP",
                               (unsigned long)guard_fault, (unsigned)bad_wheel);
                }
            }
            prev_guard_fault = guard_fault;
        }
        if (BENCH_FEEDER_ACTIVE)
        {
            FeederBenchTask();
        }
        if (BENCH_VISION_ACTIVE)
        {
            VisionBenchStep(tick_ms);
        }
        FireTelemetryStep(tick_ms);
        HardwareHealthStep(tick_ms);
        MotorTelemetryStep(tick_ms);
        last_hal_ms = tick_ms;
        have_hal_tick = true;
        /* Only the control task feeds IWDG: a stalled controller must reset. */
        HAL_IWDG_Refresh(&hiwdg1);
        if ((TickType_t)(xTaskGetTickCount() - wake) >= pdMS_TO_TICKS(FRICTION_PERIOD_MS))
            wake = xTaskGetTickCount(); /* Do not replay missed periods. */
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(FRICTION_PERIOD_MS));
    }
}

/* RTT channel 0 commands: off\n or set MASK RPM1 RPM2 RPM3\n.
 * No background keepalive: enabled commands must actually be renewed. */
static void HandleLine(const char *line)
{
    if (strcmp(line, "off") == 0)
    {
        const Friction_Command_s stopped = {0};
        (void)FrictionSubmitFrom(FRICTION_SOURCE_RTT, &stopped, HAL_GetTick());
        return;
    }
    if (FrictionDebugOwnsCommands())
    {
        return; /* Keep RTT off, reserve run for VOFA. */
    }
    long values[4] = {0};
    uint8_t valid = strncmp(line, "set ", 4) == 0;
    const char *cursor = valid ? line + 4 : line;
    for (unsigned i = 0; valid && i < 4; ++i)
    {
        char *end;
        errno = 0;
        values[i] = strtol(cursor, &end, 10);
        if (end == cursor || errno == ERANGE || (*end && !isspace((unsigned char)*end)))
        {
            valid = 0;
        }
        cursor = end;
    }
    while (isspace((unsigned char)*cursor))
    {
        ++cursor;
    }
    if (valid && !*cursor && values[0] >= 0 && values[0] <= 7)
    {
        Friction_Command_s command =
        {
            .enable_mask = (uint8_t)values[0],
            .target_rpm = {(float)values[1], (float)values[2], (float)values[3]},
        };
        Friction_Submit_Result_e result = FrictionSubmitFrom(FRICTION_SOURCE_RTT, &command, HAL_GetTick());
        if (result != FRICTION_SUBMIT_ACCEPTED)
        {
            LOGWARNING("[friction_bench] RTT command rejected: %u", (unsigned)result);
        }
    }
    else
    {
        FrictionDisable();
        LOGWARNING("[friction_bench] invalid command; stopped");
    }
}

static void DiagnosticTask(void *argument)
{
    (void)argument;
    char line[80];
    unsigned length = 0;
    uint8_t overflow = 0;
    uint32_t last_log = HAL_GetTick();
    for (;;)
    {
        if (BENCH_ENABLE_VOFA)
        {
            FrictionDebugPoll(HAL_GetTick());
        }
        /* Bound work per iteration, including malformed input. */
        for (unsigned count = 0; BENCH_ENABLE_RTT_COMMAND && count < 80 && SEGGER_RTT_HasKey(); ++count)
        {
            int key = SEGGER_RTT_GetKey();
            if (key < 0) break;
            if (key == '\r') continue;
            if (key == '\n')
            {
                line[length] = 0;
                if (!overflow) HandleLine(line);
                length = 0;
                overflow = 0;
            }
            else if (length < sizeof(line) - 1 && !overflow)
                line[length++] = (char)key;
            else
            {
                overflow = 1;
                FrictionDisable();
            }
        }
        if (BENCH_ENABLE_RTT_LOG && HAL_GetTick() - last_log >= FRICTION_LOG_PERIOD_MS)
        {
            Friction_Status_s status;
            FrictionGetStatus(&status);
            last_log = HAL_GetTick();
            LOGINFO("[FRIC] fault=%u online=%u enabled=%u age=%u dt=%u",
                    (unsigned)status.fault, status.online_mask, status.enabled_mask,
                    (unsigned)status.command_age_ms, (unsigned)status.step_ms);
            for (unsigned i = 0; i < FRICTION_MOTOR_COUNT; ++i)
            {
                if (!(BENCH_FRICTION_MASK & (1U << i)))
                {
                    LOGINFO("[F%d] DISABLED", i + 1U);
                    continue;
                }
                LOGINFO("[F%d] ref=%d rpm=%d iq_raw=%d temp=%d", i + 1,
                        (int)status.reference_rpm[i], (int)status.feedback[i].rpm,
                        status.feedback[i].current_raw, status.feedback[i].temperature_c);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

static void ImuTask(void *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    for (;;)
    {
        GimbalImuTask(GimbalBenchCalibrationAllowed());
        if ((TickType_t)(xTaskGetTickCount() - wake) >= pdMS_TO_TICKS(2U))
        {
            wake = xTaskGetTickCount();
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(2U));
    }
}

void RobotOSTaskInit(void)
{
    if (BENCH_ENABLE_USB || BENCH_FRICTION_BT_ACTIVE)
    {
        DiagnosticsTaskStart();
    }
    configASSERT(pdMS_TO_TICKS(FRICTION_PERIOD_MS) > 0);
    BaseType_t motor_ok = xTaskCreate(MotorTask, "BenchService", 1024, NULL, tskIDLE_PRIORITY + 3, NULL);
    BaseType_t imu_ok = pdPASS;
    if (BENCH_FRICTION_GIMBAL_ACTIVE && BENCH_ENABLE_IMU)
    {
        imu_ok = xTaskCreate(ImuTask, "DualIMU", 640U, NULL, tskIDLE_PRIORITY + 2U, NULL);
    }
    BaseType_t diag_ok = pdPASS;
    if (BENCH_ENABLE_VOFA || BENCH_ENABLE_RTT_COMMAND || BENCH_ENABLE_RTT_LOG)
    {
        diag_ok = xTaskCreate(DiagnosticTask, "fric_diag", 768, NULL, tskIDLE_PRIORITY + 1, NULL);
    }
    if (motor_ok != pdPASS || imu_ok != pdPASS || diag_ok != pdPASS) Error_Handler();
}

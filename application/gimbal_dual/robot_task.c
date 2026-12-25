#include "robot_task.h"
#include "gimbal.h"
#include "gimbal_imu.h"
#include "FreeRTOS.h"
#include "task.h"
#include "iwdg.h"
#include "diagnostics.h"
#include "bench_features.h"

enum { CONTROL_PERIOD_MS = 2U, IMU_PERIOD_MS = 2U };

static void ControlTask(void *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    for (;;)
    {
        GimbalTask(); /* Always called, including uncommissioned/all-off observation. */
        HAL_IWDG_Refresh(&hiwdg1);
        if ((TickType_t)(xTaskGetTickCount() - wake) >= pdMS_TO_TICKS(CONTROL_PERIOD_MS))
        {
            wake = xTaskGetTickCount();
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    }
}

static void ImuTask(void *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    for (;;)
    {
        DualRuntimeStatus_s state;
        GimbalGetStatus(&state);
        bool off = state.control.enabled_mask == 0U && state.motor_on_mask == 0U;
        if (state.output_gate)
        {
            off = off && state.motors_confirmed_off;
        }
        GimbalImuTask(off);
        if ((TickType_t)(xTaskGetTickCount() - wake) >= pdMS_TO_TICKS(IMU_PERIOD_MS))
        {
            wake = xTaskGetTickCount();
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(IMU_PERIOD_MS));
    }
}

void RobotOSTaskInit(void)
{
    if (BENCH_ENABLE_USB || BENCH_GIMBAL_BT_ACTIVE)
    {
        DiagnosticsTaskStart();
    }
    if ((BENCH_ENABLE_IMU && xTaskCreate(ImuTask, "DualIMU", 1024U, NULL, tskIDLE_PRIORITY + 2U, NULL) != pdPASS) ||
        xTaskCreate(ControlTask, "DualGimbal", 1024U, NULL, tskIDLE_PRIORITY + 3U, NULL) != pdPASS)
    {
        Error_Handler();
    }
}

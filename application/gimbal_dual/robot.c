#include "robot.h"
#include "robot_task.h"
#include "gimbal.h"
#include "gimbal_imu.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "main.h"
#include "diagnostics.h"
#include "dual_diagnostics.h"
#include "runtime_events.h"
#include "bench_features.h"
#include "diagnostics.h"
#include "bt_console_port.h"

#if BENCH_GIMBAL_BT_ACTIVE
static TextConsole_s bt_console;
#endif

void RobotInit(void)
{
    DWT_Init(SystemCoreClock / 1000000U);
    if (BENCH_ENABLE_RTT_LOG)
    {
        BSPLogInit();
    }
    RuntimeEventsInit();
    (void)GimbalInit(HAL_GetTick());
    (void)GimbalImuInit(HAL_GetTick());
    if (BENCH_ENABLE_USB || BENCH_GIMBAL_BT_ACTIVE)
    {
        (void)DualDiagnosticsInit();
    }
#if BENCH_GIMBAL_BT_ACTIVE
    {
        TextConsolePort_s bt_port = BtConsolePortInit(BT_USART10_BAUDRATE);
        if (!DiagnosticsAttachSecondaryConsole(&bt_console, &bt_port))
        {
            Error_Handler();
        }
    }
#endif
    RobotOSTaskInit();
}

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
    if (BENCH_ENABLE_USB)
    {
        (void)DiagnosticsInit("dual-gimbal", DualDiagnosticsReport);
    }
    RobotOSTaskInit();
}

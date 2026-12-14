#include "../bench_features.h"
#include "robot.h"
#include "robot_task.h"
#include "friction.h"
#include "friction_debug.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "main.h"
#include "diagnostics.h"
#include "friction_diagnostics.h"
#include "friction_usb_log.h"
#include "runtime_events.h"
#include "friction_remote_bench.h"
#include "feeder_bench.h"
#include "pitch_aim.h"
#include "fire_telemetry.h"
#include "hardware_health.h"
#include "text_console.h"
#include "bt_console_port.h"
#include <string.h>

#if BENCH_BT_UART7_ACTIVE
static TextConsole_s bt_console;
#endif

/* Chain the friction console parser, feeder parser, and temporary pitch parser.
 * The feeder/pitch headers cannot be pulled into friction_usb_log.c because that
 * file is also built into the portability test library; this file is firmware-only. */
static bool RobotConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms)
{
#if BENCH_BT_UART7_ACTIVE
    if (strcmp(line, "bt status") == 0)
    {
        BtConsoleStats_s bt;
        BtConsolePortGetStats(&bt);
        TextConsolePrint(console,
                         "[bt] UART7 started=%u baud=%lu rx_B=%lu rx_pending=%u tx_acc_B=%lu tx_done_B=%lu tx_busy=%lu drop_B=%lu ovf=%lu err=%lu rearm=%lu",
                         bt.started, (unsigned long)bt.baudrate, (unsigned long)bt.rx_bytes,
                         bt.rx_pending, (unsigned long)bt.tx_accepted_bytes,
                         (unsigned long)bt.tx_completed_bytes, (unsigned long)bt.tx_busy,
                         (unsigned long)bt.rx_dropped, (unsigned long)bt.rx_overflows,
                         (unsigned long)bt.uart_errors, (unsigned long)bt.rx_rearms);
        return true;
    }
#endif
    if (FireTelemetryConsoleCommand(console, line, now_ms))
    {
        return true;
    }
    if (HardwareHealthConsoleCommand(console, line, now_ms))
    {
        return true;
    }
    if (FrictionUsbConsoleCommand(console, line, now_ms))
    {
#if BENCH_BT_UART7_ACTIVE
        if (strcmp(line, "help") == 0)
        {
            TextConsolePrint(console, "[BT] UART7 %lu bps dual console; send 'bt status' for UART7 counters",
                             (unsigned long)BT_UART7_BAUDRATE);
        }
#endif
        if (strcmp(line, "help") == 0)
        {
            TextConsolePrint(console, "[FLOG] send 'flog' for 1kHz-window 5-motor firing telemetry");
            TextConsolePrint(console, "[HW] hw / check 一键硬件体检; hw reset 清历史闪断计数");
        }
        return true;
    }
    if (BENCH_FEEDER_ACTIVE && FeederBenchConsoleCommand(console, line, now_ms))
    {
        return true;
    }
    return BENCH_FRICTION_PITCH_ACTIVE ? PitchAimConsoleCommand(console, line, now_ms) : false;
}

void RobotInit(void)
{
    /* Derive DWT frequency from the clock actually selected by main.c. */
    DWT_Init(SystemCoreClock / 1000000U);
    if (BENCH_ENABLE_RTT_LOG || BENCH_ENABLE_RTT_COMMAND)
    {
        BSPLogInit();
    }
    RuntimeEventsInit();
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t ready = FrictionInit();
    __set_PRIMASK(primask);
    if (BENCH_ENABLE_VOFA)
    {
        Vofa_Port_s port = FrictionDebugPort();
        FrictionDebugInit(&port);
    }
    if ((BENCH_ENABLE_USB || BENCH_BT_UART7_ACTIVE) &&
        !DiagnosticsInitWithCommands("friction_bench", FrictionDiagnosticsReport,
                                     RobotConsoleCommand))
    {
        Error_Handler();
    }
    if (BENCH_ENABLE_USB || BENCH_BT_UART7_ACTIVE)
    {
        FrictionUsbLogInit();
    }
#if BENCH_BT_UART7_ACTIVE
    {
        TextConsolePort_s bt_port = BtConsolePortInit(BT_UART7_BAUDRATE);
        if (!DiagnosticsAttachSecondaryConsole(&bt_console, &bt_port))
        {
            Error_Handler();
        }
    }
#endif
    /* FrictionInit has prepared OFF; transport initialization keeps its owner. */
    FrictionRemoteBenchInit();
    /* Feeder bench registers its own CAN2 feeder instance and stays fail-closed
     * until its physical parameters are confirmed. */
    FeederBenchInit();
    /* Temporary Pitch barrel-pointing shares CAN2 (0x04/0x54) and stays disabled
     * when PITCH_AIM_ENABLE_OUTPUT == 0 until zero/limits are measured. */
    PitchAimInit();
    FireTelemetryInit();
    HardwareHealthInit();
    RobotOSTaskInit();
    if (BENCH_ENABLE_RTT_LOG)
    {
        LOGINFO("[friction_bench] config=%d mask=%d; outputs disabled", ready, BENCH_FRICTION_MASK);
    }
}

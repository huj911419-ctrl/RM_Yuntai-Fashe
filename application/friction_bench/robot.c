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
#include "gimbal_bench.h"
#include "vision_bench.h"
#include "pitch_aim.h"
#include "fire_telemetry.h"
#include "hardware_health.h"
#include "motor_telemetry.h"
#include "text_console.h"
#include "bt_console_port.h"
#include <string.h>

#if BENCH_FRICTION_BT_ACTIVE
static TextConsole_s bt_console;
#endif

/* Chain the friction console parser, feeder parser, and gimbal/pitch parser.
 * The feeder/gimbal headers cannot be pulled into friction_usb_log.c because that
 * file is also built into the portability test library; this file is firmware-only. */
static bool RobotConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms)
{
#if BENCH_FRICTION_BT_ACTIVE
    if (strcmp(line, "bt status") == 0)
    {
        BtConsoleStats_s bt;
        BtConsolePortGetStats(&bt);
        TextConsolePrint(console,
                         "[bt] %s started=%u baud=%lu rx_B=%lu rx_pending=%u tx_acc_B=%lu tx_done_B=%lu tx_busy=%lu drop_B=%lu ovf=%lu err=%lu rearm=%lu",
                         BENCH_BT_USART10_ACTIVE ? "USART10" : "UART7",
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
    if (MotorTelemetryConsoleCommand(console, line, now_ms))
    {
        return true;
    }
    if (FrictionUsbConsoleCommand(console, line, now_ms))
    {
#if BENCH_FRICTION_BT_ACTIVE
        if (strcmp(line, "help") == 0)
        {
            TextConsolePrint(console, "[BT] %s %lu bps dual console; send 'bt status' for counters",
                             BENCH_BT_USART10_ACTIVE ? "USART10" : "UART7",
                             (unsigned long)(BENCH_BT_USART10_ACTIVE ? BT_USART10_BAUDRATE : BT_UART7_BAUDRATE));
        }
#endif
        if (strcmp(line, "help") == 0)
        {
            TextConsolePrint(console, "[FLOG] send 'flog' for 1kHz-window firing telemetry");
            TextConsolePrint(console, "[HW] hw / check 一键硬件体检; hw reset 清历史闪断计数");
            TextConsolePrint(console, "[BT2] bt mode hw|motor|gimbal|pitch|yaw|fric|feeder | bt period <ms> | mstat");
            if (BENCH_FRICTION_GIMBAL_ACTIVE)
            {
                TextConsolePrint(console, "[GIMBAL] gimbal status | gimbal clear | pitch status | gtune | yrec | ytrial");
            }
            if (BENCH_USB_VISION_ACTIVE)
            {
                TextConsolePrint(console, "[VISION] vision status | vision proto std|ext | vision speed <10..20> | vision fire on|off");
            }
        }
        return true;
    }
    if (BENCH_USB_VISION_ACTIVE && VisionBenchConsoleCommand(console, line, now_ms))
    {
        return true;
    }
    if (BENCH_FEEDER_ACTIVE && FeederBenchConsoleCommand(console, line, now_ms))
    {
        return true;
    }
    if (BENCH_FRICTION_GIMBAL_ACTIVE && GimbalBenchConsoleCommand(console, line, now_ms))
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
    if ((BENCH_ENABLE_USB || BENCH_FRICTION_BT_ACTIVE) &&
        !DiagnosticsInitWithCommands("friction_bench", FrictionDiagnosticsReport,
                                     RobotConsoleCommand))
    {
        Error_Handler();
    }
    if (BENCH_ENABLE_USB || BENCH_FRICTION_BT_ACTIVE)
    {
        FrictionUsbLogInit();
    }
#if BENCH_USB_VISION_ACTIVE
    VisionBenchInit();
#endif
#if BENCH_FRICTION_BT_ACTIVE
    {
        TextConsolePort_s bt_port = BtConsolePortInit(
            BENCH_BT_USART10_ACTIVE ? BT_USART10_BAUDRATE : BT_UART7_BAUDRATE);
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
    /* Merged dual-axis gimbal (Pitch DM4310 + Yaw HT5036) shares CAN2 with feeder. */
    if (BENCH_FRICTION_GIMBAL_ACTIVE)
    {
        GimbalBenchInit();
    }
    else if (BENCH_FRICTION_PITCH_ACTIVE)
    {
        PitchAimInit();
    }
    FireTelemetryInit();
    HardwareHealthInit();
    MotorTelemetryInit();
    RobotOSTaskInit();
    if (BENCH_ENABLE_RTT_LOG)
    {
        LOGINFO("[friction_bench] config=%d mask=%d; outputs disabled", ready, BENCH_FRICTION_MASK);
    }
}

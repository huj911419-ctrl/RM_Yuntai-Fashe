#ifndef FEEDER_BENCH_H
#define FEEDER_BENCH_H

#include "feeder_control.h"
#include "feeder_drive.h"
#include "fire_permission.h"
#include "dm_mit_drive.h"
#include "text_console.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    FEEDER_USB_QUEUED = 0,
    FEEDER_USB_SYNTAX,
    FEEDER_USB_UNAVAILABLE,
    FEEDER_USB_UNSUPPORTED
} FeederUsbResult_e;

typedef struct
{
    FeederStatus_s feeder;
    FirePermissionStatus_s permission;
    DmMitDriveState_e drive_state;
    FeederMode_e command_mode;
    uint32_t drive_fault, reference_id, transaction_id;
    uint32_t command_ms;
    uint32_t port_received, port_sent, port_rejected, port_overflow;
    float disk_angle_rad, disk_rate_rad_s, temperature_c;
    bool initialized;
    bool drive_configured, drive_available, drive_have_feedback, drive_mode_confirmed;
    bool feeder_configured, permission_configured, have_command, port_initialized;
    bool jog_active, jog_reversing, jog_jam_latched;
    bool brake_active, prestage_active;
    uint8_t jog_retries;
    float jog_effort, jog_rate_target;
} FeederBenchStatus_s;

/** Compose FeederDrive + FirePermission + FeederControl on FDCAN2. Call once
 *  before RobotOSTaskInit, after FrictionInit. Fail-closed config stays silent. */
void FeederBenchInit(void);
/** Sole control-task owner; run once per motor period, after FrictionTask. */
void FeederBenchTask(void);
/** Coherent diagnostic snapshot; grants no authority. */
void FeederBenchGetStatus(FeederBenchStatus_s *status);
/** USB "feed off|single|cont" submission (no console). Generates a fresh
 *  transaction ID for off/single. cont is rejected (single-index lease never
 *  becomes continuous). */
FeederUsbResult_e FeederUsbExecute(const char *line, uint32_t now_ms);
const char *FeederUsbResultName(FeederUsbResult_e result);
/** Full "feed ..." console command (including feed status). Returns false when
 *  the line is not a feeder command, so it can chain after the friction parser. */
bool FeederBenchConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms);
/** Single-owner MotorTask helpers for gated MiniPC auto-fire. */
bool FeederBenchIsShooterReady(void);
uint16_t FeederBenchGetShotCount(void);
bool FeederBenchRequestVisionShot(uint32_t now_ms);

#endif
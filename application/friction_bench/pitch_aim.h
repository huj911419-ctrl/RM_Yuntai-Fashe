#ifndef PITCH_AIM_H
#define PITCH_AIM_H

#include "dm_mit_drive.h"
#include "pitch_aim_core.h"
#include "pitch_port.h"
#include "text_console.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    PitchAimOutput_s core_output;
    PitchAimGains_s gains;
    PitchPortStats_s port;
    DmMitDriveState_e drive_state;
    uint32_t drive_fault;
    uint32_t feedback_count;
    uint32_t gain_revision;
    float raw_motor_rad;
    float continuous_motor_rad;
    float joint_rad;
    float joint_rate_rad_s;
    float stick_raw;
    float reg_pmax_rad;
    float reg_vmax_rad_s;
    float reg_tmax_nm;
    uint8_t reg_valid_mask;
    uint8_t last_rx_data[8];
    uint8_t temp_mos_c;
    uint8_t temp_rotor_c;
    bool initialized;
    bool port_ready;
    bool drive_configured;
    bool drive_available;
    bool mode_confirmed;
    bool have_feedback;
    bool core_configured;
    bool output_enabled;
    bool remote_online;
    bool s1_is_stop;
    bool last_gain_ok;
} PitchAimStatus_s;

/** Initialize CAN2 pitch_port, DmMitDrive (0x04/0x54) and PitchAimCore.
 *  Call once before RobotOSTaskInit, after FrictionRemoteBenchInit. */
void PitchAimInit(void);
/** Sole control-task owner; run once per 1 ms motor period. */
void PitchAimTask(void);
/** Coherent diagnostic snapshot; grants no authority. */
void PitchAimGetStatus(PitchAimStatus_s *status);
/** Console command handler for "pitch ..." lines; returns false if unrelated. */
bool PitchAimConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms);

#endif

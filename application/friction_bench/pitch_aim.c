#include "../bench_features.h"
#include "pitch_aim.h"
#include "pitch_aim_config.h"
#include "friction_remote_bench.h"
#include "friction_remote_config.h"
#include "control_platform.h"
#include <errno.h>
#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define PITCH_RAD_TO_TENTH_DEG (1800.0 / 3.14159265358979323846)

static DmMitDrive_s drive;
static PitchAimCore_s core;
static PitchAimStatus_s published;

static bool initialized;
static bool port_ready;
static bool drive_configured;
static bool core_configured;
static bool pending_usb_off;
static bool pending_usb_clear;
static bool pending_gain_req;
static bool pending_usb_target_valid;
static bool pending_usb_target_new;
static float pending_usb_target_rad;
static bool usb_target_valid;
static float usb_target_rad;
static uint32_t usb_target_ms;
static PitchAimGains_s pending_gains;
static uint32_t gain_revision;
static bool last_gain_ok = true;
static float reg_pmax_rad;
static float reg_vmax_rad_s;
static float reg_tmax_nm;
static uint8_t reg_valid_mask;
static uint32_t reg_probe_ms;
static uint8_t reg_probe_idx;
static uint8_t last_rx_data[8];

static PitchAimCoreConfig_s BuildCoreConfig(void)
{
    PitchAimCoreConfig_s c = {
        .controller = {
            .control = {
                .inertia_kg_m2 = PITCH_AIM_INERTIA_KG_M2,
                .damping_nm_s_rad = PITCH_AIM_DAMPING_NM_S_RAD,
                .k_position = PITCH_AIM_K_POSITION,
                .k_velocity = PITCH_AIM_K_VELOCITY,
                .k_integral = PITCH_AIM_K_INTEGRAL,
                .integral_limit_nm = PITCH_AIM_INTEGRAL_LIMIT_NM,
                .antiwindup_rate_s = PITCH_AIM_ANTIWINDUP_RATE_S,
                .coulomb_nm = PITCH_AIM_COULOMB_NM,
                .coulomb_velocity_rad_s = PITCH_AIM_COULOMB_VELOCITY_RAD_S,
                .eso_bandwidth_rad_s = PITCH_AIM_ESO_BANDWIDTH_RAD_S,
                .eso_gain = PITCH_AIM_ESO_GAIN,
                .disturbance_limit_nm = PITCH_AIM_DISTURBANCE_LIMIT_NM,
                .compensation_limit_nm = PITCH_AIM_COMPENSATION_LIMIT_NM,
                .compensation_slew_nm_s = PITCH_AIM_COMPENSATION_SLEW_NM_S,
                .torque_limit_nm = PITCH_AIM_TORQUE_LIMIT_NM,
                .torque_slew_nm_s = PITCH_AIM_TORQUE_SLEW_NM_S,
                .dt_min_s = 0.0005f,
                .dt_max_s = (float)PITCH_AIM_MAX_STEP_MS / 1000.0f,
                .feedback_timeout_s = (float)PITCH_AIM_FEEDBACK_TIMEOUT_MS / 1000.0f,
                .reference_timeout_s = 0.10f,
                .position_min_rad = -FLT_MAX,
                .position_max_rad = FLT_MAX,
                .velocity_limit_rad_s = PITCH_AIM_MAX_MEASURED_RATE_RAD_S,
                .tracking_error_limit_rad = PITCH_AIM_MAX_TRACKING_ERROR_RAD,
                .velocity_error_filter_tau_s = 0.0f,
            },
            .pitch_enabled = true,
            .gravity_cos_nm = PITCH_AIM_GRAVITY_COS_NM,
            .gravity_sin_nm = PITCH_AIM_GRAVITY_SIN_NM,
            .joint_min_rad = PITCH_AIM_MIN_RAD,
            .joint_max_rad = PITCH_AIM_MAX_RAD,
            .joint_margin_rad = PITCH_AIM_SOFT_MARGIN_RAD,
        },
        .trajectory = {
            .max_rate_rad_s = PITCH_AIM_MAX_RATE_RAD_S,
            .acceleration_rad_s2 = PITCH_AIM_ACCEL_RAD_S2,
            .deceleration_rad_s2 = PITCH_AIM_DECEL_RAD_S2,
            .tracking_window_rad = PITCH_AIM_TRACKING_WINDOW_RAD,
        },
        .stick_deadband = PITCH_AIM_STICK_DEADBAND,
        .stick_expo = PITCH_AIM_STICK_EXPO,
        .stick_direction = PITCH_AIM_STICK_DIRECTION,
        .max_measured_rate_rad_s = PITCH_AIM_MAX_MEASURED_RATE_RAD_S,
        .max_temperature_c = PITCH_AIM_TEMPERATURE_C,
        .max_tracking_error_rad = PITCH_AIM_MAX_TRACKING_ERROR_RAD,
        .arm_dwell_ms = PITCH_AIM_ARM_DWELL_MS,
        .max_step_ms = PITCH_AIM_MAX_STEP_MS,
        .feedback_timeout_ms = PITCH_AIM_FEEDBACK_TIMEOUT_MS,
        .output_enabled = (PITCH_AIM_ENABLE_OUTPUT != 0),
    };
    return c;
}

static void PublishSnapshot(bool remote_online, bool s1_is_stop, float stick_raw, uint32_t now)
{
    PitchAimStatus_s next = {0};
    next.initialized = initialized;
    next.port_ready = port_ready;
    next.drive_configured = drive_configured;
    next.core_configured = core_configured;
    next.output_enabled = (PITCH_AIM_ENABLE_OUTPUT != 0);
    next.remote_online = remote_online;
    next.s1_is_stop = s1_is_stop;
    next.stick_raw = stick_raw;
    next.core_output = core.output;
    next.gains = (PitchAimGains_s){
        .k_position = core.config.controller.control.k_position,
        .k_velocity = core.config.controller.control.k_velocity,
        .k_integral = core.config.controller.control.k_integral,
        .gravity_cos_nm = core.config.controller.gravity_cos_nm,
        .gravity_sin_nm = core.config.controller.gravity_sin_nm,
    };
    next.gain_revision = gain_revision;
    next.last_gain_ok = last_gain_ok;
    next.reg_pmax_rad = reg_pmax_rad;
    next.reg_vmax_rad_s = reg_vmax_rad_s;
    next.reg_tmax_nm = reg_tmax_nm;
    next.reg_valid_mask = reg_valid_mask;
    memcpy(next.last_rx_data, last_rx_data, sizeof(next.last_rx_data));
    if (drive_configured)
    {
        next.drive_state = drive.state;
        next.drive_fault = drive.fault;
        next.drive_available = DmMitDriveAvailable(&drive, now);
        next.mode_confirmed = drive.mode_confirmed;
        next.have_feedback = drive.have_feedback;
        next.feedback_count = drive.feedback_count;
        next.raw_motor_rad = drive.feedback.raw_motor_position_rad;
        next.continuous_motor_rad = (float)drive.continuous_motor_rad;
        next.joint_rad = drive.mechanical_rad;
        next.joint_rate_rad_s = drive.have_feedback
            ? drive.feedback.motor_velocity_rad_s *
                  (float)drive.config.protocol.direction /
                  drive.config.protocol.motor_rad_per_joint_rad
            : 0.0f;
        next.temp_mos_c = drive.feedback.mos_temperature_c;
        next.temp_rotor_c = drive.feedback.rotor_temperature_c;
    }
    PitchPortGetStats(&next.port);

    uint32_t lock = ControlPlatformEnter();
    published = next;
    ControlPlatformExit(lock);
}

void PitchAimInit(void)
{
    if (!BENCH_FRICTION_PITCH_ACTIVE)
    {
        return;
    }
    const uint32_t now = ControlPlatformNowMs();
    port_ready = PitchPortInit(PITCH_AIM_ESC_ID, PITCH_AIM_MASTER_ID);

    static const DmMitDriveConfig_s drive_cfg = {
        .protocol = {
            .esc_id = PITCH_AIM_ESC_ID,
            .master_id = PITCH_AIM_MASTER_ID,
            .pmax_rad = PITCH_AIM_MIT_PMAX_RAD,
            .vmax_rad_s = PITCH_AIM_MIT_VMAX_RAD_S,
            .tmax_nm = PITCH_AIM_MIT_TMAX_NM,
            .motor_torque_limit_nm = PITCH_AIM_TORQUE_LIMIT_NM,
            .joint_torque_limit_nm = PITCH_AIM_TORQUE_LIMIT_NM,
            .motor_rad_per_joint_rad = PITCH_AIM_TRANSMISSION,
            .direction = PITCH_AIM_DIRECTION,
            .command_timeout_ms = 100U,
            .protocol_confirmed = true,
        },
        .feedback_timeout_ms = PITCH_AIM_FEEDBACK_TIMEOUT_MS,
        .setup_timeout_ms = PITCH_AIM_SETUP_TIMEOUT_MS,
        .retry_ms = PITCH_AIM_RETRY_MS,
        .temperature_limit_c = PITCH_AIM_TEMPERATURE_C,
        .position_zero_motor_rad = PITCH_AIM_ZERO_MOTOR_RAD,
        .position_wrap_rad = PITCH_AIM_WRAP_MOTOR_RAD,
        .encoder_confirmed = true,
    };
    drive_configured = DmMitDriveInit(&drive, &drive_cfg, now);

    PitchAimCoreConfig_s core_cfg = BuildCoreConfig();
    core_configured = PitchAimCoreInit(&core, &core_cfg);
    initialized = true;
    PublishSnapshot(false, false, 0.0f, now);
}

static void InspectCanFrame(const DmMitFrame_s *frame)
{
    if (frame == NULL || frame->length != 8U || frame->id != PITCH_AIM_MASTER_ID)
    {
        return;
    }
    const uint8_t *b = frame->data;
    if ((b[0] | ((uint16_t)b[1] << 8)) == PITCH_AIM_ESC_ID && b[2] == 0x33U)
    {
        float val = 0.0f;
        memcpy(&val, &b[4], sizeof(val));
        if (isfinite(val) && val > 0.0f)
        {
            if (b[3] == 0x15U)
            {
                reg_pmax_rad = val;
                reg_valid_mask |= 1U;
            }
            else if (b[3] == 0x16U)
            {
                reg_vmax_rad_s = val;
                reg_valid_mask |= 2U;
            }
            else if (b[3] == 0x17U)
            {
                reg_tmax_nm = val;
                reg_valid_mask |= 4U;
            }
        }
        return;
    }
    if ((b[0] & 0xFU) == (PITCH_AIM_ESC_ID & 0xFU))
    {
        memcpy(last_rx_data, b, sizeof(last_rx_data));
    }
}

void PitchAimTask(void)
{
    if (!BENCH_FRICTION_PITCH_ACTIVE || !initialized)
    {
        return;
    }
    const uint32_t now = ControlPlatformNowMs();

    PitchPortCan_s can;
    while (PitchPortPop(&can))
    {
        InspectCanFrame(&can.frame);
        DmMitDriveReceive(&drive, &can.frame, can.received_ms, now);
    }

    uint32_t lock = ControlPlatformEnter();
    bool req_off = pending_usb_off;
    bool req_clear = pending_usb_clear;
    bool req_gain = pending_gain_req;
    bool req_target_new = pending_usb_target_new;
    bool req_target_valid = pending_usb_target_valid;
    float req_target_rad = pending_usb_target_rad;
    PitchAimGains_s gain_copy = pending_gains;
    pending_usb_off = false;
    pending_usb_clear = false;
    pending_gain_req = false;
    pending_usb_target_new = false;
    ControlPlatformExit(lock);

    if (req_clear)
    {
        PitchAimCoreClearUsbInhibit(&core);
    }
    if (req_off)
    {
        usb_target_valid = false;
        PitchAimCoreInhibit(&core, PITCH_AIM_FAULT_USB_OFF, true);
    }
    if (req_target_new && req_target_valid && !req_off)
    {
        usb_target_valid = true;
        usb_target_rad = req_target_rad;
        usb_target_ms = now;
    }
    if (req_gain)
    {
        bool ok = PitchAimCoreSetGains(&core, &gain_copy);
        last_gain_ok = ok;
        if (ok)
        {
            ++gain_revision;
        }
    }

    bool usb_target_active = usb_target_valid &&
                             (now - usb_target_ms <= PITCH_AIM_USB_LEASE_MS);
    if (!usb_target_active)
    {
        usb_target_valid = false;
    }

    bool remote_online = false;
    bool s1_is_stop = false;
    float stick_raw = 0.0f;
#if BENCH_FRICTION_REMOTE_ACTIVE
    FrictionRemoteBenchStatus_s rc;
    FrictionRemoteBenchGetStatus(&rc);
    remote_online = rc.initialized && rc.observed_online && rc.observed_input.valid &&
                    (now - rc.observed_input.received_ms <= FRICTION_REMOTE_TIMEOUT_MS);
    if (remote_online)
    {
        s1_is_stop = (rc.observed_input.s1 == FRICTION_REMOTE_STOP_S1);
        stick_raw = rc.observed_input.channel[PITCH_AIM_STICK_CHANNEL];
    }
#endif

    if (!core.armed && !core.usb_inhibited &&
        (usb_target_active ||
         (remote_online && s1_is_stop && fabsf(stick_raw) <= PITCH_AIM_STICK_DEADBAND) ||
         (PITCH_AIM_ENABLE_OUTPUT == 0)))
    {
        (void)DmMitDriveRecoverOff(&drive, now);
    }

    bool drive_available = DmMitDriveAvailable(&drive, now);
    bool drive_running = drive_available && drive.state == DM_MIT_RUNNING && drive.feedback.on;
    float joint_rate = drive.have_feedback
        ? drive.feedback.motor_velocity_rad_s *
              (float)drive.config.protocol.direction /
              drive.config.protocol.motor_rad_per_joint_rad
        : 0.0f;

    const PitchAimInput_s input = {
        .joint_rad = drive.mechanical_rad,
        .joint_rate_rad_s = joint_rate,
        .temperature_c = fmaxf((float)drive.feedback.mos_temperature_c,
                               (float)drive.feedback.rotor_temperature_c),
        .motor_ms = drive.feedback.received_ms,
        .feedback_valid = drive.have_feedback,
        .drive_available = drive_available,
        .drive_running = drive_running,
        .stick_raw = stick_raw,
        .remote_online = remote_online,
        .s1_is_stop = s1_is_stop,
        .usb_target_rad = usb_target_rad,
        .usb_target_active = usb_target_active,
    };

    PitchAimOutput_s out;
    PitchAimCoreStep(&core, &input, now, &out);

    bool enable_cmd = (PITCH_AIM_ENABLE_OUTPUT != 0) && core.configured && out.enable;
    float torque_cmd = enable_cmd ? out.torque_nm : 0.0f;

    if (port_ready && drive_configured)
    {
        DmMitFrame_s frame;
        bool sent_by_drive = DmMitDriveStep(&drive, enable_cmd, torque_cmd, now, now, &frame);
        if (sent_by_drive)
        {
            if (!PitchPortSend(&frame))
            {
                DmMitDriveFault(&drive, DM_DRIVE_TX);
                PitchAimCoreInhibit(&core, PITCH_AIM_FAULT_MOTOR, false);
                DmMitFrame_s stop;
                if (DmMitDriveDisable(&drive, &stop))
                {
                    (void)PitchPortSend(&stop);
                }
            }
        }
        else if (drive.state == DM_MIT_READY && !core.armed &&
                 reg_valid_mask != 7U && now - reg_probe_ms >= 50U)
        {
            static const uint8_t regs[3] = {0x15U, 0x16U, 0x17U};
            uint8_t reg_id = regs[reg_probe_idx % 3U];
            for (unsigned attempt = 0U; attempt < 3U; ++attempt)
            {
                unsigned idx = (reg_probe_idx + attempt) % 3U;
                if ((reg_valid_mask & (1U << idx)) == 0U)
                {
                    reg_id = regs[idx];
                    reg_probe_idx = (uint8_t)((idx + 1U) % 3U);
                    break;
                }
            }
            DmMitFrame_s probe = {
                .id = 0x7FFU,
                .length = 4U,
                .data = {
                    (uint8_t)(PITCH_AIM_ESC_ID & 0xFFU),
                    (uint8_t)(PITCH_AIM_ESC_ID >> 8),
                    0x33U,
                    reg_id
                }
            };
            (void)PitchPortSend(&probe);
            reg_probe_ms = now;
        }
    }

    PublishSnapshot(remote_online, s1_is_stop, stick_raw, now);
}

void PitchAimGetStatus(PitchAimStatus_s *status)
{
    if (status == NULL)
    {
        return;
    }
    uint32_t lock = ControlPlatformEnter();
    *status = published;
    ControlPlatformExit(lock);
}

static const char *DriveStageName(DmMitDriveState_e stage)
{
    static const char *const names[] = {
        "UNCONFIGURED", "STOPPING", "CHECK_MODE", "READY",
        "PRIMED", "STARTING", "RUNNING", "FAULT"
    };
    return (unsigned)stage < sizeof(names) / sizeof(names[0]) ? names[stage] : "INVALID";
}

static const char *CtrlStateName(PitchAimState_e state)
{
    static const char *const names[] = {"DISARMED", "STARTING", "ACTIVE", "FAULT"};
    return (unsigned)state < sizeof(names) / sizeof(names[0]) ? names[state] : "INVALID";
}

static void FormatTenthDeg(float rad, const char **sign_out, long *whole_out, long *frac_out)
{
    int32_t tenths = TextConsoleScaled((double)rad * PITCH_RAD_TO_TENTH_DEG, 1.0);
    *sign_out = tenths < 0 ? "-" : "";
    long abs_tenths = tenths < 0 ? -(long)tenths : (long)tenths;
    *whole_out = abs_tenths / 10L;
    *frac_out = abs_tenths % 10L;
}

static const char *ParseFloat(const char *cursor, float *value)
{
    if (cursor == NULL || value == NULL)
    {
        return NULL;
    }
    while (*cursor == ' ' || *cursor == '\t')
    {
        ++cursor;
    }
    char *end = NULL;
    errno = 0;
    float parsed = strtof(cursor, &end);
    if (end == cursor || errno == ERANGE || !isfinite(parsed) ||
        (*end != '\0' && *end != ' ' && *end != '\t'))
    {
        return NULL;
    }
    *value = parsed;
    return end;
}

static bool EndOfLine(const char *cursor)
{
    while (cursor != NULL && (*cursor == ' ' || *cursor == '\t'))
    {
        ++cursor;
    }
    return cursor != NULL && *cursor == '\0';
}

bool PitchAimConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms)
{
    (void)now_ms;
    if (console == NULL || line == NULL ||
        strncmp(line, "pitch", 5U) != 0 || (line[5] != '\0' && line[5] != ' '))
    {
        return false;
    }
    if (!BENCH_FRICTION_PITCH_ACTIVE)
    {
        TextConsolePrint(console, "PITCH,enabled=0; BENCH_ENABLE_FRICTION_PITCH=0");
        return true;
    }
    if (strcmp(line, "pitch") == 0 || strcmp(line, "pitch help") == 0)
    {
        TextConsolePrint(console, "[PITCH] pitch status | pitch target <rad> | pitch off | pitch clear | pitch gain <kp> <kv> <ki> <g_cos> [g_sin]");
        return true;
    }
    if (strcmp(line, "pitch status") == 0)
    {
        PitchAimStatus_s s;
        PitchAimGetStatus(&s);
        if (!s.initialized)
        {
            TextConsolePrint(console, "PITCH,init=0");
            return true;
        }
        const char *raw_sign = "";
        long raw_whole = 0;
        long raw_frac = 0;
        const char *j_sign = "";
        long j_whole = 0;
        long j_frac = 0;
        FormatTenthDeg(s.raw_motor_rad, &raw_sign, &raw_whole, &raw_frac);
        FormatTenthDeg(s.joint_rad, &j_sign, &j_whole, &j_frac);

        TextConsolePrint(console,
            "PITCH_CFG,output_en=%u,core_cfg=%u,port=%u,esc=0x%02x,master=0x%02x,min_mrad=%ld,max_mrad=%ld,zero_mrad=%ld",
            (unsigned)s.output_enabled, (unsigned)s.core_configured, (unsigned)s.port_ready,
            PITCH_AIM_ESC_ID, PITCH_AIM_MASTER_ID,
            (long)TextConsoleScaled(PITCH_AIM_MIN_RAD, 1000.0),
            (long)TextConsoleScaled(PITCH_AIM_MAX_RAD, 1000.0),
            (long)TextConsoleScaled(PITCH_AIM_ZERO_MOTOR_RAD, 1000.0));
        TextConsolePrint(console,
            "PITCH_DRIVE,stage=%s,mode_ok=%u,avail=%u,fb=%u,fb_cnt=%lu,fault=0x%lx,temp_C=%u/%u",
            DriveStageName(s.drive_state), (unsigned)s.mode_confirmed,
            (unsigned)s.drive_available, (unsigned)s.have_feedback,
            (unsigned long)s.feedback_count, (unsigned long)s.drive_fault,
            s.temp_mos_c, s.temp_rotor_c);
        TextConsolePrint(console,
            "PITCH_ANGLE,raw_mrad=%ld,raw_deg=%s%ld.%01ld,joint_mrad=%ld,joint_deg=%s%ld.%01ld,rate_mrad_s=%ld",
            (long)TextConsoleScaled(s.raw_motor_rad, 1000.0), raw_sign, raw_whole, raw_frac,
            (long)TextConsoleScaled(s.joint_rad, 1000.0), j_sign, j_whole, j_frac,
            (long)TextConsoleScaled(s.joint_rate_rad_s, 1000.0));
        TextConsolePrint(console,
            "PITCH_CTRL,state=%s,en=%u,usb_mode=%u,target_mrad=%ld,torque_mNm=%ld,grav_mNm=%ld,fault=0x%lx,active=0x%lx,dwell_ms=%lu,usb_off=%u",
            CtrlStateName(s.core_output.state), (unsigned)s.core_output.enable,
            (unsigned)s.core_output.usb_mode,
            (long)TextConsoleScaled(s.core_output.target_rad, 1000.0),
            (long)TextConsoleScaled(s.core_output.torque_nm, 1000.0),
            (long)TextConsoleScaled(s.core_output.gravity_nm, 1000.0),
            (unsigned long)s.core_output.fault, (unsigned long)s.core_output.active_fault,
            (unsigned long)s.core_output.arm_dwell_ms, (unsigned)s.core_output.usb_inhibited);
        TextConsolePrint(console,
            "PITCH_RC,online=%u,s1_stop=%u,ch1_milli=%ld,centered=%u",
            (unsigned)s.remote_online, (unsigned)s.s1_is_stop,
            (long)TextConsoleScaled(s.stick_raw, 1000.0),
            (unsigned)s.core_output.stick_centered);
        TextConsolePrint(console,
            "PITCH_GAIN,kp_milli=%ld,kv_milli=%ld,ki_milli=%ld,gcos_mNm=%ld,gsin_mNm=%ld,rev=%lu,last_ok=%u",
            (long)TextConsoleScaled(s.gains.k_position, 1000.0),
            (long)TextConsoleScaled(s.gains.k_velocity, 1000.0),
            (long)TextConsoleScaled(s.gains.k_integral, 1000.0),
            (long)TextConsoleScaled(s.gains.gravity_cos_nm, 1000.0),
            (long)TextConsoleScaled(s.gains.gravity_sin_nm, 1000.0),
            (unsigned long)s.gain_revision, (unsigned)s.last_gain_ok);
        TextConsolePrint(console,
            "PITCH_PORT,rx=%lu,tx=%lu,rej=%lu,ovf=%lu",
            (unsigned long)s.port.received, (unsigned long)s.port.sent,
            (unsigned long)s.port.rejected, (unsigned long)s.port.overflow);
        TextConsolePrint(console,
            "PITCH_REGS,pmax_mrad=%ld,vmax_mrad_s=%ld,tmax_mNm=%ld,ok=0x%x",
            (long)TextConsoleScaled(s.reg_pmax_rad, 1000.0),
            (long)TextConsoleScaled(s.reg_vmax_rad_s, 1000.0),
            (long)TextConsoleScaled(s.reg_tmax_nm, 1000.0),
            (unsigned)s.reg_valid_mask);
        TextConsolePrint(console,
            "PITCH_RAW,bytes=%02x %02x %02x %02x %02x %02x %02x %02x",
            s.last_rx_data[0], s.last_rx_data[1], s.last_rx_data[2], s.last_rx_data[3],
            s.last_rx_data[4], s.last_rx_data[5], s.last_rx_data[6], s.last_rx_data[7]);
        if ((s.reg_valid_mask & 1U) != 0U && s.reg_pmax_rad > 0.0f)
        {
            float true_raw = s.raw_motor_rad * (s.reg_pmax_rad / PITCH_AIM_MIT_PMAX_RAD);
            const char *t_sign = "";
            long t_whole = 0;
            long t_frac = 0;
            FormatTenthDeg(true_raw, &t_sign, &t_whole, &t_frac);
            TextConsolePrint(console,
                "PITCH_TRUE,raw_mrad=%ld,raw_deg=%s%ld.%01ld",
                (long)TextConsoleScaled(true_raw, 1000.0), t_sign, t_whole, t_frac);
        }
        return true;
    }
    if (strcmp(line, "pitch off") == 0)
    {
        uint32_t lock = ControlPlatformEnter();
        pending_usb_off = true;
        pending_usb_target_valid = false;
        pending_usb_target_new = false;
        ControlPlatformExit(lock);
        TextConsolePrint(console, "[OK] PITCH_OFF: 已排队失能并锁存，需 pitch clear 后再由 S1 停止+右摇杆回中解锁。");
        return true;
    }
    if (strncmp(line, "pitch target", 12U) == 0 && (line[12] == ' ' || line[12] == '\t'))
    {
        float rad = 0.0f;
        const char *cursor = ParseFloat(line + 12U, &rad);
        if (cursor == NULL || !EndOfLine(cursor))
        {
            TextConsolePrint(console, "[ERR] SYNTAX: pitch target <rad>");
            return true;
        }
        const float soft_min = PITCH_AIM_MIN_RAD + PITCH_AIM_SOFT_MARGIN_RAD;
        const float soft_max = PITCH_AIM_MAX_RAD - PITCH_AIM_SOFT_MARGIN_RAD;
        if (rad < soft_min || rad > soft_max)
        {
            TextConsolePrint(console, "[ERR] RANGE: target_mrad=%ld outside [%ld, %ld]",
                (long)TextConsoleScaled(rad, 1000.0),
                (long)TextConsoleScaled(soft_min, 1000.0),
                (long)TextConsoleScaled(soft_max, 1000.0));
            return true;
        }
        uint32_t lock = ControlPlatformEnter();
        bool available = initialized && published.output_enabled && published.core_configured;
        bool busy = published.core_output.enable && !published.core_output.usb_mode;
        if (available && !busy)
        {
            pending_usb_target_rad = rad;
            pending_usb_target_valid = true;
            pending_usb_target_new = true;
        }
        ControlPlatformExit(lock);
        if (!available)
        {
            TextConsolePrint(console, "[ERR] UNAVAILABLE: PITCH_AIM_ENABLE_OUTPUT=0 or config invalid.");
            return true;
        }
        if (busy)
        {
            TextConsolePrint(console, "[ERR] BUSY: DT7 remote currently owns Pitch.");
            return true;
        }
        TextConsolePrint(console, "[OK] PITCH_TARGET,rad_mrad=%ld,lease_ms=%u",
            (long)TextConsoleScaled(rad, 1000.0), PITCH_AIM_USB_LEASE_MS);
        return true;
    }
    if (strcmp(line, "pitch clear") == 0)
    {
        uint32_t lock = ControlPlatformEnter();
        pending_usb_clear = true;
        ControlPlatformExit(lock);
        TextConsolePrint(console, "[OK] PITCH_CLEAR: 已请求清除 USB 停机锁存（不会直接使能，仍需 S1 停止+右摇杆回中 300ms）。");
        return true;
    }
    if (strncmp(line, "pitch gain", 10U) == 0 && (line[10] == ' ' || line[10] == '\t'))
    {
        PitchAimGains_s g = {0};
        const char *cursor = ParseFloat(line + 10U, &g.k_position);
        cursor = ParseFloat(cursor, &g.k_velocity);
        cursor = ParseFloat(cursor, &g.k_integral);
        cursor = ParseFloat(cursor, &g.gravity_cos_nm);
        if (cursor == NULL)
        {
            TextConsolePrint(console, "[ERR] SYNTAX: pitch gain <kp> <kv> <ki> <g_cos> [g_sin]");
            return true;
        }
        if (!EndOfLine(cursor))
        {
            cursor = ParseFloat(cursor, &g.gravity_sin_nm);
            if (cursor == NULL || !EndOfLine(cursor))
            {
                TextConsolePrint(console, "[ERR] SYNTAX: pitch gain <kp> <kv> <ki> <g_cos> [g_sin]");
                return true;
            }
        }
        if (g.k_position <= 0.0f || g.k_position > PITCH_AIM_GAIN_KP_MAX ||
            g.k_velocity < 0.0f || g.k_velocity > PITCH_AIM_GAIN_KV_MAX ||
            g.k_integral < 0.0f || g.k_integral > PITCH_AIM_GAIN_KI_MAX ||
            fabsf(g.gravity_cos_nm) > PITCH_AIM_GAIN_GRAVITY_MAX ||
            fabsf(g.gravity_sin_nm) > PITCH_AIM_GAIN_GRAVITY_MAX)
        {
            TextConsolePrint(console, "[ERR] RANGE: 增益超出允许范围。");
            return true;
        }
        uint32_t lock = ControlPlatformEnter();
        bool busy = !initialized || published.core_output.enable ||
                    published.drive_state == DM_MIT_RUNNING || pending_gain_req;
        if (!busy)
        {
            pending_gains = g;
            pending_gain_req = true;
        }
        ControlPlatformExit(lock);
        if (busy)
        {
            TextConsolePrint(console, "[ERR] BUSY: 仅在电机失能停用态允许修改 Pitch 增益。");
            return true;
        }
        TextConsolePrint(console, "[OK] PITCH_GAIN: 参数已排队，用 pitch status 核对 rev 与 last_ok。");
        return true;
    }

    TextConsolePrint(console, "[ERR] SYNTAX: 可用 pitch status / pitch target <rad> / pitch off / pitch clear / pitch gain <kp> <kv> <ki> <g_cos> [g_sin]");
    return true;
}

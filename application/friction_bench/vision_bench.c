/** @file vision_bench.c
 *  @brief DGE_hero MiniPC auto-aim glue over UART7 or USB CDC for friction_bench. */
#include "../bench_features.h"
#include "vision_bench.h"
#if BENCH_UART7_VISION_ACTIVE
#include "uart7_vision_port.h"
#elif BENCH_USB_VISION_ACTIVE
#include "usb_vision_port.h"
#endif
#include "gimbal_bench.h"
#include "friction_remote_bench.h"
#include "friction_remote_config.h"
#include "feeder_bench.h"
#include "control_platform.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define VISION_CMD_TIMEOUT_MS          200U
#define VISION_MANUAL_OVERRIDE_MS      500U
#define VISION_IMU_TX_PERIOD_MS        2U
#define VISION_STATUS_TX_PERIOD_MS     20U
#define VISION_DEFAULT_BULLET_SPEED    15.5f
#define VISION_SHOOT_COOLDOWN_MS       500U
#define VISION_RX_BYTE_BUDGET          128U

#if BENCH_VISION_ACTIVE

static void VisionPortInit(void)
{
#if BENCH_UART7_VISION_ACTIVE
    Uart7VisionPortInit(VISION_UART7_BAUDRATE);
#else
    UsbVisionPortInit();
#endif
}

static bool VisionPortPop(uint8_t *byte, uint32_t *received_ms)
{
#if BENCH_UART7_VISION_ACTIVE
    Uart7VisionByte_s b;
    if (!Uart7VisionPortPop(&b))
    {
        return false;
    }
#else
    UsbVisionByte_s b;
    if (!UsbVisionPortPop(&b))
    {
        return false;
    }
#endif
    *byte = b.byte;
    *received_ms = b.received_ms;
    return true;
}

static bool VisionPortSend(const uint8_t *bytes, uint16_t len)
{
#if BENCH_UART7_VISION_ACTIVE
    return Uart7VisionPortSend(bytes, len);
#else
    return UsbVisionPortSend(bytes, len);
#endif
}

static DgeVisionParser_s parser;
static DgeVisionCmd_s last_cmd;
static bool have_cmd;
static bool prev_cmd_shoot;
static bool have_shoot_seq;
static uint8_t last_shoot_seq;
static uint32_t last_accepted_shot_ms;
static uint32_t manual_override_until_ms;
static bool manual_override_active;
static uint32_t last_imu_tx_ms;
static uint32_t last_status_tx_ms;
static uint32_t tx_imu_count;
static uint32_t tx_status_count;
static uint32_t auto_shots;
static uint32_t blocked_shots;

static float bullet_speed_mps = VISION_DEFAULT_BULLET_SPEED;
static bool extended_tx;
static bool fire_enabled = true;

static bool last_track_active;
static bool last_barrel_forward;
static bool last_level_ready;
static bool last_rc_online;
static uint8_t last_mode;

static VisionBenchControlInput_s published_input;

void VisionBenchInit(void)
{
    DgeVisionParserInit(&parser);
    memset(&last_cmd, 0, sizeof(last_cmd));
    memset(&published_input, 0, sizeof(published_input));
    have_cmd = false;
    prev_cmd_shoot = false;
    have_shoot_seq = false;
    last_shoot_seq = 0U;
    last_accepted_shot_ms = 0U;
    manual_override_until_ms = 0U;
    manual_override_active = false;
    last_imu_tx_ms = 0U;
    last_status_tx_ms = 0U;
    tx_imu_count = 0U;
    tx_status_count = 0U;
    auto_shots = 0U;
    blocked_shots = 0U;
    bullet_speed_mps = VISION_DEFAULT_BULLET_SPEED;
    extended_tx = false;
    fire_enabled = true;
    last_track_active = false;
    last_barrel_forward = false;
    last_level_ready = false;
    last_rc_online = false;
    last_mode = DGE_VISION_MODE_IDLE;
    VisionPortInit();
}

void VisionBenchStep(uint32_t now_ms)
{
    uint8_t rx_byte = 0U;
    uint32_t rx_ms = 0U;
    for (unsigned n = 0U; n < VISION_RX_BYTE_BUDGET && VisionPortPop(&rx_byte, &rx_ms); ++n)
    {
        DgeVisionCmd_s parsed;
        if (DgeVisionParserPush(&parser, rx_byte, rx_ms, &parsed) == DGE_VISION_PARSE_ACCEPTED)
        {
            last_cmd = parsed;
            have_cmd = true;
        }
    }

    static GimbalBenchStatus_s gb;
    GimbalBenchGetStatus(&gb);
    bool imu_valid = gb.initialized && gb.imu.port_ready &&
                     gb.imu.sensor_state == BMI088_SENSOR_READY &&
                     gb.imu.sensor_fault == 0U &&
                     gb.imu.attitude.state == ATTITUDE_TRACKING &&
                     gb.imu.attitude.fault == 0U &&
                     gb.imu.attitude.valid;
    bool barrel_forward = imu_valid &&
                          fabsf(gb.imu.attitude.roll_rad) < 1.0f &&
                          fabsf(gb.imu.attitude.pitch_rad) < 1.25f;
    bool gimbal_armed = gb.initialized &&
                        gb.runtime.control.enabled_mask == GIMBAL_BOTH_AXES &&
                        gb.runtime.control.fault == 0U;

    bool level_ready = gb.initialized && gb.boot_level_done;
    bool rc_online = false;
    bool auto_aim_selected = true;
#if BENCH_FRICTION_REMOTE_ACTIVE
    static FrictionRemoteBenchStatus_s rc;
    FrictionRemoteBenchGetStatus(&rc);
    rc_online = rc.initialized && rc.remote.online && rc.observed_input.valid;
    auto_aim_selected = (!rc_online) || (rc.observed_input.s1 == FRICTION_REMOTE_AUTO_AIM_S1);
    if (rc.initialized && rc.gimbal_input.valid)
    {
        float db = gb.runtime.configuration.remote.deadband;
        if (db <= 0.0f)
        {
            db = 0.06f;
        }
        if (fabsf(rc.gimbal_input.channel[0]) > db ||
            fabsf(rc.gimbal_input.channel[1]) > db)
        {
            manual_override_until_ms = now_ms + VISION_MANUAL_OVERRIDE_MS;
            manual_override_active = true;
        }
    }
#endif
    if (manual_override_active && (int32_t)(now_ms - manual_override_until_ms) >= 0)
    {
        manual_override_active = false;
    }

    bool cmd_fresh = have_cmd && (uint32_t)(now_ms - last_cmd.received_ms) <= VISION_CMD_TIMEOUT_MS;
    bool allow_track = gimbal_armed && barrel_forward && level_ready &&
                       !manual_override_active && auto_aim_selected;
    bool track_active = allow_track && cmd_fresh && last_cmd.control;

    uint32_t lock = ControlPlatformEnter();
    bool fire_en = fire_enabled;
    bool ext_tx = extended_tx;
    float speed_mps = bullet_speed_mps;
    published_input = (VisionBenchControlInput_s){
        .allow_track = allow_track,
        .cmd_fresh = cmd_fresh,
        .cmd = last_cmd
    };
    ControlPlatformExit(lock);

    last_track_active = track_active;
    last_barrel_forward = barrel_forward;
    last_level_ready = level_ready;
    last_rc_online = rc_online;

    /* Gated auto-fire on shoot==1 while tracking is active and DT7 RC is online. */
    if (fire_en && track_active && last_cmd.shoot)
    {
        bool trigger = false;
        if (last_cmd.extended)
        {
            if (!have_shoot_seq || last_cmd.shoot_seq != last_shoot_seq)
            {
                trigger = true;
            }
        }
        else if (!prev_cmd_shoot ||
                 (uint32_t)(now_ms - last_accepted_shot_ms) >= VISION_SHOOT_COOLDOWN_MS)
        {
            trigger = true;
        }
        if (trigger)
        {
            if (rc_online && FeederBenchRequestVisionShot(now_ms))
            {
                ++auto_shots;
                last_accepted_shot_ms = now_ms;
                if (last_cmd.extended)
                {
                    have_shoot_seq = true;
                    last_shoot_seq = last_cmd.shoot_seq;
                }
            }
            else
            {
                ++blocked_shots;
            }
        }
    }
    prev_cmd_shoot = cmd_fresh && last_cmd.shoot;

    /* Stagger TX packets: 0xAA IMU on even ms (500 Hz),
     * 0xBB/0xBC status on odd ms (50 Hz) so two packets never collide. */
    uint8_t mode = (imu_valid && barrel_forward && gimbal_armed && level_ready && auto_aim_selected)
                       ? DGE_VISION_MODE_AUTO_AIM
                       : DGE_VISION_MODE_IDLE;
    last_mode = mode;

    if ((now_ms & 1U) == 0U && imu_valid &&
        (uint32_t)(now_ms - last_imu_tx_ms) >= VISION_IMU_TX_PERIOD_MS)
    {
        float dge_q[4];
        uint8_t pkt[DGE_VISION_IMU_LEN];
        DgeVisionQuaternionFromAttitude(gb.imu.attitude.quaternion, dge_q);
        if (DgeVisionEncodeImu(dge_q, pkt) && VisionPortSend(pkt, sizeof(pkt)))
        {
            ++tx_imu_count;
            last_imu_tx_ms = now_ms;
        }
    }
    else if ((now_ms & 1U) == 1U &&
             (uint32_t)(now_ms - last_status_tx_ms) >= VISION_STATUS_TX_PERIOD_MS)
    {
        DgeVisionStatus_s st = {
            .bullet_speed_mps = speed_mps,
            .mode = mode,
            .shooter_ready = rc_online && auto_aim_selected && FeederBenchIsShooterReady(),
            .shot_count = FeederBenchGetShotCount(),
            .vx_self_mps = 0.0f,
            .vy_self_mps = 0.0f,
            .ft_angle_rad = 0.0f
        };
        if (ext_tx)
        {
            uint8_t pkt[DGE_VISION_EXT_STATUS_LEN];
            if (DgeVisionEncodeExtStatus(&st, pkt) && VisionPortSend(pkt, sizeof(pkt)))
            {
                ++tx_status_count;
                last_status_tx_ms = now_ms;
            }
        }
        else
        {
            uint8_t pkt[DGE_VISION_STATUS_LEN];
            if (DgeVisionEncodeStatus(&st, pkt) && VisionPortSend(pkt, sizeof(pkt)))
            {
                ++tx_status_count;
                last_status_tx_ms = now_ms;
            }
        }
    }
}

void VisionBenchGetControlInput(VisionBenchControlInput_s *out)
{
    if (out == NULL)
    {
        return;
    }
    uint32_t lock = ControlPlatformEnter();
    *out = published_input;
    ControlPlatformExit(lock);
}

bool VisionBenchConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms)
{
    if (console == NULL || line == NULL ||
        strncmp(line, "vision", 6U) != 0 ||
        (line[6] != '\0' && line[6] != ' '))
    {
        return false;
    }
    if (strcmp(line, "vision") == 0 || strcmp(line, "vision status") == 0)
    {
#if BENCH_UART7_VISION_ACTIVE
        Uart7VisionPortStats_s u7;
        Uart7VisionPortGetStats(&u7);
#else
        UsbVisionPortStats_s usb;
        UsbVisionPortGetStats(&usb);
#endif
        uint32_t lock = ControlPlatformEnter();
        bool fire_en = fire_enabled;
        bool ext_tx = extended_tx;
        float speed_mps = bullet_speed_mps;
        DgeVisionCmd_s cmd = last_cmd;
        bool got = have_cmd;
        uint32_t rx_cc = parser.rx_cc;
        uint32_t rx_cd = parser.rx_cd;
        uint32_t rx_bad = parser.rx_bad;
        uint32_t txi = tx_imu_count;
        uint32_t txs = tx_status_count;
        uint32_t as = auto_shots;
        uint32_t bs = blocked_shots;
        bool trk = last_track_active;
        bool fwd = last_barrel_forward;
        bool lvl = last_level_ready;
        bool rc_ok = last_rc_online;
        bool ov = manual_override_active;
        uint8_t mode = last_mode;
        ControlPlatformExit(lock);

        long age_ms = got ? (long)(now_ms - cmd.received_ms) : -1L;
#if BENCH_UART7_VISION_ACTIVE
        TextConsolePrint(console,
            "VISION,link=UART7,baud=%lu,started=%u,proto=%s,mode=%u,speed_cmps=%ld,fire_en=%u,track=%u,fwd=%u,lvl=%u,rc=%u,man_ov=%u",
            (unsigned long)u7.baudrate, (unsigned)u7.started, ext_tx ? "ext" : "std",
            (unsigned)mode, (long)TextConsoleScaled(speed_mps, 100.0),
            (unsigned)fire_en, (unsigned)trk, (unsigned)fwd, (unsigned)lvl, (unsigned)rc_ok, (unsigned)ov);
        TextConsolePrint(console,
            "VISION_IO,rx_cc=%lu,rx_cd=%lu,rx_bad=%lu,rx_ovf=%lu,tx_imu=%lu,tx_st=%lu,tx_busy=%lu,io_err=%lu,rearm=%lu",
            (unsigned long)rx_cc, (unsigned long)rx_cd, (unsigned long)rx_bad,
            (unsigned long)u7.rx_overflows, (unsigned long)txi, (unsigned long)txs,
            (unsigned long)u7.tx_busy, (unsigned long)u7.io_errors, (unsigned long)u7.rx_rearms);
#else
        TextConsolePrint(console,
            "VISION,usb_cfg=%u,dtr=%u,proto=%s,mode=%u,speed_cmps=%ld,fire_en=%u,track=%u,fwd=%u,lvl=%u,rc=%u,man_ov=%u",
            (unsigned)usb.configured, (unsigned)usb.dtr, ext_tx ? "ext" : "std",
            (unsigned)mode, (long)TextConsoleScaled(speed_mps, 100.0),
            (unsigned)fire_en, (unsigned)trk, (unsigned)fwd, (unsigned)lvl, (unsigned)rc_ok, (unsigned)ov);
        TextConsolePrint(console,
            "VISION_IO,rx_cc=%lu,rx_cd=%lu,rx_bad=%lu,rx_ovf=%lu,tx_imu=%lu,tx_st=%lu,tx_busy=%lu,io_err=%lu",
            (unsigned long)rx_cc, (unsigned long)rx_cd, (unsigned long)rx_bad,
            (unsigned long)usb.rx_overflows, (unsigned long)txi, (unsigned long)txs,
            (unsigned long)usb.tx_busy, (unsigned long)usb.io_errors);
#endif
        TextConsolePrint(console,
            "VISION_CMD,age_ms=%ld,ctrl=%u,shoot=%u,ext=%u,seq=%u,yaw_mrad=%ld,pitch_mrad=%ld,auto_shots=%lu,blocked=%lu",
            age_ms, (unsigned)cmd.control, (unsigned)cmd.shoot, (unsigned)cmd.extended,
            (unsigned)cmd.shoot_seq,
            (long)TextConsoleScaled(cmd.yaw_rad, 1000.0),
            (long)TextConsoleScaled(cmd.pitch_rad, 1000.0),
            (unsigned long)as, (unsigned long)bs);
        return true;
    }
    if (strcmp(line, "vision proto std") == 0)
    {
        uint32_t lock = ControlPlatformEnter();
        extended_tx = false;
        ControlPlatformExit(lock);
        TextConsolePrint(console, "[OK] VISION proto=std (0xAA+0xBB)");
        return true;
    }
    if (strcmp(line, "vision proto ext") == 0)
    {
        uint32_t lock = ControlPlatformEnter();
        extended_tx = true;
        ControlPlatformExit(lock);
        TextConsolePrint(console, "[OK] VISION proto=ext (0xAA+0xBC CRC8)");
        return true;
    }
    if (strcmp(line, "vision fire on") == 0)
    {
        uint32_t lock = ControlPlatformEnter();
        fire_enabled = true;
        ControlPlatformExit(lock);
        TextConsolePrint(console, "[OK] VISION fire_en=1");
        return true;
    }
    if (strcmp(line, "vision fire off") == 0)
    {
        uint32_t lock = ControlPlatformEnter();
        fire_enabled = false;
        ControlPlatformExit(lock);
        TextConsolePrint(console, "[OK] VISION fire_en=0");
        return true;
    }
    if (strncmp(line, "vision speed ", 13U) == 0)
    {
        char *end = NULL;
        float val = strtof(line + 13U, &end);
        if (end == line + 13U || *end != '\0' || !isfinite(val) || val < 10.0f || val > 20.0f)
        {
            TextConsolePrint(console, "[ERR] VISION: speed must be 10.0..20.0 m/s");
            return true;
        }
        uint32_t lock = ControlPlatformEnter();
        bullet_speed_mps = val;
        ControlPlatformExit(lock);
        TextConsolePrint(console, "[OK] VISION speed_cmps=%ld", (long)TextConsoleScaled(val, 100.0));
        return true;
    }
    TextConsolePrint(console, "[ERR] VISION: vision status | vision proto std|ext | vision speed <10..20> | vision fire on|off");
    return true;
}

#else

void VisionBenchInit(void) {}
void VisionBenchStep(uint32_t now_ms) { (void)now_ms; }
void VisionBenchGetControlInput(VisionBenchControlInput_s *out)
{
    if (out != NULL)
    {
        memset(out, 0, sizeof(*out));
    }
}
bool VisionBenchConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms)
{
    (void)console;
    (void)line;
    (void)now_ms;
    return false;
}

#endif

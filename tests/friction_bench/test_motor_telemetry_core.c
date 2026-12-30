#include "motor_telemetry_core.h"
#include "text_console.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned CountFields(const char *s)
{
    if (s == NULL || *s == '\0')
    {
        return 0U;
    }
    unsigned count = 1U;
    for (const char *p = s; *p != '\0'; ++p)
    {
        if (*p == ',')
        {
            ++count;
        }
    }
    return count;
}

static void AssertMatchesColumns(const char *tag, const char *line)
{
    size_t tag_len = strlen(tag);
    assert(strncmp(line, tag, tag_len) == 0 && line[tag_len] == ',');
    unsigned expected_cols = CountFields(MotorTelemColumnsForTag(tag));
    unsigned actual_cols = CountFields(line + tag_len + 1U);
    assert(expected_cols > 0U && actual_cols == expected_cols);
}

static void TestModes(void)
{
    BtTelemetryMode_e m;
    assert(MotorTelemParseMode("hw", &m) && m == BT_TELEM_HW);
    assert(MotorTelemParseMode("health", &m) && m == BT_TELEM_HW);
    assert(MotorTelemParseMode("motor", &m) && m == BT_TELEM_MOTOR);
    assert(MotorTelemParseMode("all", &m) && m == BT_TELEM_MOTOR);
    assert(MotorTelemParseMode("tune", &m) && m == BT_TELEM_MOTOR);
    assert(MotorTelemParseMode("live", &m) && m == BT_TELEM_MOTOR);
    assert(MotorTelemParseMode("gimbal", &m) && m == BT_TELEM_GIMBAL);
    assert(MotorTelemParseMode("pitch", &m) && m == BT_TELEM_PITCH);
    assert(MotorTelemParseMode("yaw", &m) && m == BT_TELEM_YAW);
    assert(MotorTelemParseMode("fric", &m) && m == BT_TELEM_FRIC);
    assert(MotorTelemParseMode("friction", &m) && m == BT_TELEM_FRIC);
    assert(MotorTelemParseMode("feeder", &m) && m == BT_TELEM_FEEDER);
    assert(MotorTelemParseMode("feed", &m) && m == BT_TELEM_FEEDER);
    assert(!MotorTelemParseMode("invalid", &m));
    assert(!MotorTelemParseMode(NULL, &m));

    assert(strcmp(MotorTelemModeName(BT_TELEM_HW), "hw") == 0);
    assert(strcmp(MotorTelemModeName(BT_TELEM_MOTOR), "motor") == 0);
    assert(MotorTelemDefaultPeriodMs(BT_TELEM_MOTOR) >= MotorTelemMinPeriodMs(BT_TELEM_MOTOR));
    assert(MotorTelemDefaultPeriodMs(BT_TELEM_PITCH) >= MotorTelemMinPeriodMs(BT_TELEM_PITCH));
    assert(MotorTelemMinPeriodMs(BT_TELEM_MOTOR) == 80U);
    assert(MotorTelemMinPeriodMs(BT_TELEM_GIMBAL) == 60U);
    assert(MotorTelemMinPeriodMs(BT_TELEM_PITCH) == 40U);
    assert(MotorTelemMinPeriodMs(BT_TELEM_HW) == 200U);
}

static void TestWindowAndFormatting(void)
{
    MotorTelemWindow_s w;
    MotorTelemWindowReset(&w);

    MotorTelemSample_s s1 = {
        .rc_online = true, .s1 = 2U, .s2 = 3U, .ch0 = -0.15f, .ch1 = 0.25f, .wheel = 0.0f,
        .fric_rpm = {4950.0f, 4800.0f, 4920.0f}, .fric_target_rpm = 5000.0f,
        .fric_iq_raw = {2200, -14500, 3100}, .fric_sat_mask = 0x02U,
        .fric_temp_c = {33U, 36U, 34U},
        .fric_online_mask = 7U, .fric_enabled_mask = 7U, .fric_ready_mask = 7U, .fric_fault = 0U,
        .feeder_state = 2U, .feeder_fault = 0U, .feeder_indexes = 5U,
        .feeder_angle_rad = 1.234f, .feeder_rate_rad_s = -4.5f, .feeder_effort = -0.72f,
        .feeder_temp_c = 38.0f, .feeder_prestage = false, .feeder_jog = false,
        .gimbal_en_mask = 3U, .gimbal_run_mask = 3U, .gimbal_fault = 0U, .imu_ok = true,
        .pitch_ref_rad = 0.12f, .pitch_imu_rad = 0.10f, .pitch_err_rad = 0.02f,
        .pitch_mech_rad = 0.09f, .pitch_rate_rad_s = -0.45f, .pitch_torque_nm = 1.35f,
        .pitch_grav_nm = 1.18f, .pitch_temp_c = 35U,
        .yaw_ref_rad = -0.50f, .yaw_imu_rad = -0.48f, .yaw_err_rad = -0.02f,
        .yaw_mech_rad = -0.47f, .yaw_world_rate_rad_s = 0.30f, .yaw_joint_vel_rad_s = 0.20f,
        .yaw_base_rate_rad_s = 0.10f, .yaw_vcmd_rad_s = -0.19f, .yaw_torque_nm = -0.85f,
        .yaw_mode = 0x1CU, .yaw_fault_code = 0U
    };
    MotorTelemSample_s s2 = s1;
    s2.fric_rpm[1] = 4680.0f; /* 320 RPM dip */
    s2.fric_iq_raw[1] = 15200;
    s2.fric_sat_mask = 0x06U;
    s2.feeder_rate_rad_s = 6.2f;
    s2.feeder_effort = 0.88f;
    s2.pitch_err_rad = -0.05f;
    s2.pitch_rate_rad_s = 1.10f;
    s2.pitch_torque_nm = -2.20f;
    s2.yaw_err_rad = 0.06f;
    s2.yaw_vcmd_rad_s = 0.90f;
    s2.yaw_torque_nm = 1.40f;

    MotorTelemWindowObserve(&w, &s1);
    MotorTelemWindowObserve(&w, &s2);
    assert(w.samples == 2U);
    assert(fabsf(w.fric_rpm_min[1] - 4680.0f) < 0.01f);
    assert(w.fric_iq_abs_max[1] == 15200);
    assert(w.fric_sat_ms[1] == 2U && w.fric_sat_ms[2] == 1U);
    assert(fabsf(w.fric_max_dip_rpm - 320.0f) < 0.01f);
    assert(fabsf(w.feeder_rate_abs_max - 6.2f) < 0.01f);
    assert(fabsf(w.feeder_eff_abs_max - 0.88f) < 0.01f);
    assert(fabsf(w.pitch_err_abs_max - 0.05f) < 0.01f);
    assert(fabsf(w.pitch_rate_abs_max - 1.10f) < 0.01f);
    assert(fabsf(w.pitch_trq_abs_max - 2.20f) < 0.01f);
    assert(fabsf(w.yaw_err_abs_max - 0.06f) < 0.01f);
    assert(fabsf(w.yaw_vcmd_abs_max - 0.90f) < 0.01f);
    assert(fabsf(w.yaw_trq_abs_max - 1.40f) < 0.01f);

    char buf[TEXT_CONSOLE_LINE_SIZE];
    size_t n;

    n = MotorTelemFormatMT1(buf, sizeof(buf), 1234U, 123456U, &s2, &w);
    assert(n > 0U && n < 250U);
    AssertMatchesColumns("MT1", buf);
    assert(strstr(buf, ",4680,") != NULL);
    assert(strstr(buf, ",15200,") != NULL);

    n = MotorTelemFormatMT2(buf, sizeof(buf), 1234U, 123456U, &s2, &w);
    assert(n > 0U && n < 250U);
    AssertMatchesColumns("MT2", buf);

    n = MotorTelemFormatMTP(buf, sizeof(buf), 1234U, 123456U, &s2, &w);
    assert(n > 0U && n <= 126U);
    AssertMatchesColumns("MTP", buf);

    n = MotorTelemFormatMTY(buf, sizeof(buf), 1234U, 123456U, &s2, &w);
    assert(n > 0U && n <= 126U);
    AssertMatchesColumns("MTY", buf);

    n = MotorTelemFormatMTF(buf, sizeof(buf), 1234U, 123456U, &s2, &w);
    assert(n > 0U && n <= 126U);
    AssertMatchesColumns("MTF", buf);

    n = MotorTelemFormatMTD(buf, sizeof(buf), 1234U, 123456U, &s2, &w);
    assert(n > 0U && n <= 126U);
    AssertMatchesColumns("MTD", buf);

    /* Non-finite values must sanitize to 0 without corrupting CSV syntax. */
    MotorTelemSample_s bad = s1;
    bad.fric_rpm[0] = NAN;
    bad.pitch_torque_nm = INFINITY;
    bad.yaw_err_rad = -INFINITY;
    bad.feeder_effort = NAN;
    MotorTelemWindow_s bad_win;
    MotorTelemWindowReset(&bad_win);
    MotorTelemWindowObserve(&bad_win, &bad);
    n = MotorTelemFormatMT1(buf, sizeof(buf), 1U, 10U, &bad, &bad_win);
    assert(n > 0U && strstr(buf, "nan") == NULL && strstr(buf, "inf") == NULL);
    AssertMatchesColumns("MT1", buf);
    n = MotorTelemFormatMT2(buf, sizeof(buf), 1U, 10U, &bad, &bad_win);
    assert(n > 0U && strstr(buf, "nan") == NULL && strstr(buf, "inf") == NULL);
    AssertMatchesColumns("MT2", buf);

    /* Small buffer must fail safely returning 0. */
    assert(MotorTelemFormatMT1(buf, 16U, 1U, 10U, &s1, &w) == 0U);
}

int main(void)
{
    TestModes();
    TestWindowAndFormatting();
    puts("motor_telemetry_core tests passed");
    return 0;
}

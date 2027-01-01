#include "hardware_health_core.h"
#include "attitude.h"
#include "bmi088_sensor.h"
#include "dm_mit_drive.h"
#include "dual_gimbal.h"
#include "feeder_control.h"
#include "friction_control.h"
#include "ht_fdcan.h"
#include "ht_fdcan_drive.h"
#include "pitch_aim_core.h"
#include <assert.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static void AssertValidUtf8(const char *s)
{
    const unsigned char *p = (const unsigned char *)s;
    while (*p != '\0')
    {
        if (*p < 0x80U)
        {
            ++p;
        }
        else if ((*p & 0xE0U) == 0xC0U)
        {
            assert((p[1] & 0xC0U) == 0x80U);
            p += 2;
        }
        else if ((*p & 0xF0U) == 0xE0U)
        {
            assert((p[1] & 0xC0U) == 0x80U);
            assert((p[2] & 0xC0U) == 0x80U);
            p += 3;
        }
        else if ((*p & 0xF8U) == 0xF0U)
        {
            assert((p[1] & 0xC0U) == 0x80U);
            assert((p[2] & 0xC0U) == 0x80U);
            assert((p[3] & 0xC0U) == 0x80U);
            p += 4;
        }
        else
        {
            assert(0 && "invalid UTF-8 sequence");
        }
    }
}

static void TestLinkTracker(void)
{
    HwLinkTracker_s trk;
    HwLinkTrackerInit(&trk);
    assert(!trk.ever_online && !trk.online && trk.drop_count == 0U);

    /* Initial offline before ever coming online must NOT count as a drop. */
    HwLinkTrackerStep(&trk, false, 100U);
    assert(!trk.ever_online && !trk.online && trk.drop_count == 0U);
    assert(HwLinkTrackerCurrentOutageMs(&trk, 150U) == 0U);

    /* First online marks ever_online. */
    HwLinkTrackerStep(&trk, true, 200U);
    assert(trk.ever_online && trk.online && trk.drop_count == 0U);
    assert(HwLinkTrackerCurrentOutageMs(&trk, 250U) == 0U);

    /* First drop starts outage timer and increments drop_count. */
    HwLinkTrackerStep(&trk, false, 1000U);
    assert(trk.ever_online && !trk.online && trk.drop_count == 1U);
    assert(HwLinkTrackerCurrentOutageMs(&trk, 1250U) == 250U);

    /* Ongoing outage updates max_outage_ms. */
    HwLinkTrackerStep(&trk, false, 1300U);
    assert(trk.drop_count == 1U && trk.max_outage_ms == 300U);

    /* Recover locks max_outage_ms across transition. */
    HwLinkTrackerStep(&trk, true, 1450U);
    assert(trk.online && trk.drop_count == 1U && trk.max_outage_ms == 450U);
    assert(HwLinkTrackerCurrentOutageMs(&trk, 1500U) == 0U);

    /* Second, shorter outage keeps earlier max_outage_ms. */
    HwLinkTrackerStep(&trk, false, 2000U);
    HwLinkTrackerStep(&trk, true, 2100U);
    assert(trk.drop_count == 2U && trk.max_outage_ms == 450U);

    /* Third, longer outage updates max_outage_ms across uint32 wrap. */
    HwLinkTrackerStep(&trk, false, UINT32_MAX - 99U);
    HwLinkTrackerStep(&trk, true, 900U);
    assert(trk.drop_count == 3U && trk.max_outage_ms == 1000U);

    /* Reset history while online clears drop_count/max_outage_ms, keeps ever_online. */
    HwLinkTrackerResetHistory(&trk, 1200U);
    assert(trk.online && trk.ever_online && trk.drop_count == 0U && trk.max_outage_ms == 0U);

    /* Reset history while offline clears ever_online as well. */
    HwLinkTrackerStep(&trk, false, 1300U);
    assert(trk.drop_count == 1U);
    HwLinkTrackerResetHistory(&trk, 1350U);
    assert(!trk.online && !trk.ever_online && trk.drop_count == 0U && trk.max_outage_ms == 0U);
}

static void TestSwitchNames(void)
{
    assert(strcmp(HwS1Name(1U), "上(自瞄)") == 0);
    assert(strcmp(HwS1Name(3U), "中(手动)") == 0);
    assert(strcmp(HwS1Name(2U), "下(停/手动)") == 0);
    assert(strcmp(HwS1Name(0U), "未知") == 0);
    assert(strcmp(HwS1Name(9U), "未知") == 0);

    assert(strcmp(HwS2Name(1U), "上") == 0);
    assert(strcmp(HwS2Name(3U), "中") == 0);
    assert(strcmp(HwS2Name(2U), "下") == 0);
    assert(strcmp(HwS2Name(0U), "未知") == 0);
}

static void TestFaultFormatters(void)
{
    char buf[64];
    char small[12];

    HwFormatFrictionFault(0U, buf, sizeof(buf));
    assert(strcmp(buf, "无") == 0);

    HwFormatFrictionFault(FRICTION_FAULT_OFFLINE | FRICTION_FAULT_TEMPERATURE, buf, sizeof(buf));
    assert(strcmp(buf, "电机掉线+超温") == 0);
    AssertValidUtf8(buf);

    HwFormatFeederFault(0U, buf, sizeof(buf));
    assert(strcmp(buf, "无") == 0);
    HwFormatFeederFault(FEEDER_JAM | FEEDER_MOVE_TIMEOUT, buf, sizeof(buf));
    assert(strcmp(buf, "卡弹+拨弹超时") == 0);
    AssertValidUtf8(buf);

    HwFormatPitchFault(0U, buf, sizeof(buf));
    assert(strcmp(buf, "无") == 0);
    HwFormatPitchFault(PITCH_AIM_FAULT_REMOTE | PITCH_AIM_FAULT_LIMIT, buf, sizeof(buf));
    assert(strcmp(buf, "遥控断连+超限位") == 0);
    AssertValidUtf8(buf);

    HwFormatDmDriveFault(0U, buf, sizeof(buf));
    assert(strcmp(buf, "无") == 0);
    HwFormatDmDriveFault(DM_DRIVE_MODE | DM_DRIVE_TIMEOUT, buf, sizeof(buf));
    assert(strcmp(buf, "模式非MIT+通信超时") == 0);
    AssertValidUtf8(buf);

    /* Small buffer must stop cleanly without splitting any multi-byte UTF-8 char. */
    HwFormatFeederFault(FEEDER_JAM | FEEDER_MOVE_TIMEOUT | FEEDER_FEEDBACK, small, sizeof(small));
    AssertValidUtf8(small);
    assert(strlen(small) < sizeof(small));

    /* HighTorque S2 drive fault, motor error, and mode formatters. */
    HwFormatHtDriveFault(0U, buf, sizeof(buf));
    assert(strcmp(buf, "无") == 0);
    HwFormatHtDriveFault(HT_FAULT_MODEL | HT_FAULT_MOTOR_ERROR | HT_FAULT_TRACKING, buf, sizeof(buf));
    assert(strcmp(buf, "型号不符+电机报错+跟踪超差") == 0);
    AssertValidUtf8(buf);
    HwFormatHtDriveFault(HT_FAULT_CONFIG | HT_FAULT_TIMEOUT | HT_FAULT_TX, small, sizeof(small));
    AssertValidUtf8(small);
    assert(strlen(small) < sizeof(small));

    HwFormatHtMotorError(HT_ERR_NONE, buf, sizeof(buf));
    assert(strcmp(buf, "无") == 0);
    HwFormatHtMotorError(HT_ERR_COMM_TIMEOUT, buf, sizeof(buf));
    assert(strcmp(buf, "通信超时(0x15)") == 0);
    HwFormatHtMotorError(HT_ERR_MAIN_LOOP_TIMEOUT, buf, sizeof(buf));
    assert(strcmp(buf, "内环超时(0x0F)") == 0);
    HwFormatHtMotorError(0x2AU, buf, sizeof(buf));
    assert(strcmp(buf, "错误码0x2a") == 0);
    AssertValidUtf8(buf);

    HwFormatHtMode(HT_MODE_VEL, buf, sizeof(buf));
    assert(strcmp(buf, "速度环") == 0);
    HwFormatHtMode(HT_MODE_STOP, buf, sizeof(buf));
    assert(strcmp(buf, "停止") == 0);
    HwFormatHtMode(HT_MODE_FAULT, buf, sizeof(buf));
    assert(strcmp(buf, "故障") == 0);
    HwFormatHtMode(HT_MODE_CALIB_CUR_ZERO, buf, sizeof(buf));
    assert(strcmp(buf, "校零中") == 0);
    HwFormatHtMode(0x99U, buf, sizeof(buf));
    assert(strcmp(buf, "模式0x99") == 0);
    AssertValidUtf8(buf);

    /* IMU sensor + attitude combined fault formatter. */
    HwFormatImuFault(0U, 0U, buf, sizeof(buf));
    assert(strcmp(buf, "无") == 0);
    HwFormatImuFault(BMI088_SENSOR_ERROR_IO | BMI088_SENSOR_ERROR_ID, ATTITUDE_FAULT_TIMING, buf, sizeof(buf));
    assert(strcmp(buf, "SPI通信错+芯片ID错+采样周期超时") == 0);
    AssertValidUtf8(buf);
    HwFormatImuFault(BMI088_SENSOR_ERROR_IO | BMI088_SENSOR_ERROR_TIMEOUT, ATTITUDE_FAULT_SOURCE, small, sizeof(small));
    AssertValidUtf8(small);
    assert(strlen(small) < sizeof(small));

    /* DualGimbal fault formatter. */
    HwFormatDualGimbalFault(0U, buf, sizeof(buf));
    assert(strcmp(buf, "无") == 0);
    HwFormatDualGimbalFault(DUAL_FAULT_LIMIT | DUAL_FAULT_TRACKING | DUAL_FAULT_TRANSPORT, buf, sizeof(buf));
    assert(strcmp(buf, "触限位+跟踪超差+CAN发失败") == 0);
    AssertValidUtf8(buf);
    HwFormatDualGimbalFault(DUAL_FAULT_REMOTE | DUAL_FAULT_MOTOR | DUAL_FAULT_LIMIT, small, sizeof(small));
    AssertValidUtf8(small);
    assert(strlen(small) < sizeof(small));

    /* Signed tenths-of-degree formatter including -0.x° and LONG_MIN. */
    HwFormatDeciDeg(0L, buf, sizeof(buf));
    assert(strcmp(buf, "0.0°") == 0);
    HwFormatDeciDeg(5L, buf, sizeof(buf));
    assert(strcmp(buf, "0.5°") == 0);
    HwFormatDeciDeg(-5L, buf, sizeof(buf));
    assert(strcmp(buf, "-0.5°") == 0);
    HwFormatDeciDeg(-123L, buf, sizeof(buf));
    assert(strcmp(buf, "-12.3°") == 0);
    HwFormatDeciDeg(LONG_MIN, buf, sizeof(buf));
    assert(buf[0] == '-');
    AssertValidUtf8(buf);
}

int main(void)
{
    TestLinkTracker();
    TestSwitchNames();
    TestFaultFormatters();
    puts("hardware_health_core tests passed");
    return 0;
}

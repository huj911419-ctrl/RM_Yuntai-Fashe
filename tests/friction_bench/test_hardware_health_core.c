#include "hardware_health_core.h"
#include "dm_mit_drive.h"
#include "feeder_control.h"
#include "friction_control.h"
#include "pitch_aim_core.h"
#include <assert.h>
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
    assert(strcmp(HwS1Name(1U), "上(停)") == 0);
    assert(strcmp(HwS1Name(3U), "中(低速)") == 0);
    assert(strcmp(HwS1Name(2U), "下(高速)") == 0);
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
}

int main(void)
{
    TestLinkTracker();
    TestSwitchNames();
    TestFaultFormatters();
    puts("hardware_health_core tests passed");
    return 0;
}

#include "shot_event_log.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static ShotEventSample_s MakeIdleSample(uint32_t now_ms, float angle_rad, uint32_t indexes)
{
    ShotEventSample_s s;
    memset(&s, 0, sizeof(s));
    s.now_ms = now_ms;
    for (unsigned i = 0U; i < 3U; ++i)
    {
        s.ref_rpm[i] = 3500.0f;
        s.rpm[i] = 3500.0f;
        s.current_raw[i] = 600;
    }
    s.enabled_mask = 7U;
    s.online_mask = 7U;
    s.feeder_state = 1U;
    s.completed_indexes = indexes;
    s.disk_angle_rad = angle_rad;
    return s;
}

static void ApplyWheelLoad(ShotEventSample_s *s, unsigned wheel_count, float rpm, int16_t iq)
{
    for (unsigned i = 0U; i < 3U; ++i)
    {
        if (i < wheel_count)
        {
            s->rpm[i] = rpm;
            s->current_raw[i] = iq;
        }
        else
        {
            s->rpm[i] = s->ref_rpm[i];
            s->current_raw[i] = 600;
        }
    }
}

static void TestNormalAndDelayedAndDryAndDouble(void)
{
    ShotEventLog_s log;
    ShotEventLogInit(&log);
    uint32_t ms = 100U;
    uint32_t idx = 0U;
    float ang = 0.34f;

    /* Idle baseline */
    for (int i = 0; i < 10; ++i)
    {
        ShotEventSample_s s = MakeIdleSample(ms++, ang, idx);
        ShotEventLogStep(&log, &s);
    }

    /* 1. Normal shot: tx=2, bite before done (dt_done_bite < 0), slight overshoot 0.05 rad then settle */
    uint32_t cmd1 = ms;
    for (int k = 0; k < 220; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms, ang, idx);
        s.have_command = true;
        s.command_mode = 1U;
        s.tx_id = 2U;
        s.command_ms = cmd1;
        s.feeder_state = (k < 200) ? 2U : 4U;
        s.effort = (k < 180) ? 0.65f : 0.1f;
        if (k < 200)
        {
            float frac = (float)(k + 1) / 200.0f;
            float bump = (k > 150) ? 0.05f * sinf((float)(k - 150) * 3.14159f / 50.0f) : 0.0f;
            s.disk_angle_rad = 0.34f + (float)SHOT_EVENT_INDEX_RAD * frac + bump;
            s.disk_rate_rad_s = 6.0f;
        }
        else
        {
            s.disk_angle_rad = 0.34f + (float)SHOT_EVENT_INDEX_RAD;
            s.disk_rate_rad_s = 0.05f;
        }
        if (k >= 120 && k < 140)
        {
            ApplyWheelLoad(&s, 3U, 2400.0f, 12000);
        }
        ang = s.disk_angle_rad;
        ShotEventLogStep(&log, &s);
        ++ms;
    }
    ++idx;
    for (int k = 0; k < 420; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms++, ang, idx);
        s.have_command = true;
        s.command_mode = 1U;
        s.tx_id = 2U;
        s.command_ms = cmd1;
        ShotEventLogStep(&log, &s);
    }

    ShotEventRecord_s pop[4];
    uint32_t n = ShotEventLogPopUnread(&log, pop, 4U);
    assert(n == 1U);
    assert(pop[0].shot_seq == 1U);
    assert(pop[0].tx_id == 2U);
    assert(pop[0].has_start && pop[0].has_done && pop[0].has_bite);
    assert(pop[0].bite_count == 1U);
    assert(pop[0].bite_ms == cmd1 + 120U);
    assert(pop[0].done_ms == cmd1 + 220U);
    assert((int32_t)(pop[0].bite_ms - pop[0].done_ms) == -100);
    assert(pop[0].max_angle_rad > pop[0].end_angle_rad);
    assert(fabsf(pop[0].park_angle_rad - 0.34f) < 1e-4f);

    /* 2. Delayed bite: bite occurs +65 ms AFTER done_ms */
    uint32_t cmd2 = ms;
    for (int k = 0; k < 150; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms++, ang, idx);
        s.have_command = true;
        s.command_mode = 1U;
        s.tx_id = 3U;
        s.command_ms = cmd2;
        s.feeder_state = 2U;
        s.disk_angle_rad = ang + (float)SHOT_EVENT_INDEX_RAD / 150.0f;
        s.disk_rate_rad_s = 7.0f;
        ang = s.disk_angle_rad;
        ShotEventLogStep(&log, &s);
    }
    ++idx;
    for (int k = 0; k < 420; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms, ang, idx);
        s.have_command = true;
        s.command_mode = 1U;
        s.tx_id = 3U;
        s.command_ms = cmd2;
        if (k >= 65 && k < 85)
        {
            ApplyWheelLoad(&s, 2U, 2600.0f, -11000);
        }
        ShotEventLogStep(&log, &s);
        ++ms;
    }
    n = ShotEventLogPopUnread(&log, pop, 4U);
    assert(n == 1U);
    assert(pop[0].has_done && pop[0].has_bite);
    assert(pop[0].bite_count == 1U);
    assert((int32_t)(pop[0].bite_ms - pop[0].done_ms) == 65);

    /* 3. Dry shot: zero bites through index + 400 ms tail (even with 1 wheel brief glitch) */
    uint32_t cmd3 = ms;
    for (int k = 0; k < 120; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms++, ang, idx);
        s.have_command = true;
        s.command_mode = 1U;
        s.tx_id = 4U;
        s.command_ms = cmd3;
        s.feeder_state = 2U;
        s.disk_angle_rad = ang + (float)SHOT_EVENT_INDEX_RAD / 120.0f;
        s.disk_rate_rad_s = 8.0f;
        if (k >= 40 && k < 50)
        {
            ApplyWheelLoad(&s, 1U, 2500.0f, 10000); /* single wheel only: must NOT trigger */
        }
        ang = s.disk_angle_rad;
        ShotEventLogStep(&log, &s);
    }
    ++idx;
    for (int k = 0; k < 410; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms++, ang, idx);
        s.have_command = true;
        s.command_mode = 1U;
        s.tx_id = 4U;
        s.command_ms = cmd3;
        ShotEventLogStep(&log, &s);
    }
    n = ShotEventLogPopUnread(&log, pop, 4U);
    assert(n == 1U);
    assert(pop[0].has_done && !pop[0].has_bite);
    assert(pop[0].bite_count == 0U);

    /* 4. Double shot on single command: bites separated by 120 ms (>= 10 ms quiet and >= 80 ms blank) */
    uint32_t cmd4 = ms;
    for (int k = 0; k < 120; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms, ang, idx);
        s.have_command = true;
        s.command_mode = 1U;
        s.tx_id = 5U;
        s.command_ms = cmd4;
        s.feeder_state = 2U;
        s.disk_angle_rad = ang + (float)SHOT_EVENT_INDEX_RAD / 120.0f;
        s.disk_rate_rad_s = 8.0f;
        if (k >= 50 && k < 70)
        {
            ApplyWheelLoad(&s, 3U, 2500.0f, 12000);
        }
        ang = s.disk_angle_rad;
        ShotEventLogStep(&log, &s);
        ++ms;
    }
    ++idx;
    for (int k = 0; k < 410; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms, ang, idx);
        s.have_command = true;
        s.command_mode = 1U;
        s.tx_id = 5U;
        s.command_ms = cmd4;
        if (k >= 50 && k < 70) /* 50 + 120 = 170 => 120 ms after 1st bite, 100 ms quiet */
        {
            ApplyWheelLoad(&s, 3U, 2550.0f, 11800);
        }
        ShotEventLogStep(&log, &s);
        ++ms;
    }
    n = ShotEventLogPopUnread(&log, pop, 4U);
    assert(n == 1U);
    assert(pop[0].bite_count == 2U);
    assert(pop[0].bite_ms == cmd4 + 50U);
    assert(pop[0].has_bite2 && pop[0].bite2_ms == cmd4 + 170U);
    assert(pop[0].bite_angle_rad > pop[0].park_angle_rad && pop[0].bite_angle_rad <= pop[0].end_angle_rad);

    /* 5. Unexpected slip bite during idle */
    for (int k = 0; k < 40; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms, ang, idx);
        if (k >= 10 && k < 25)
        {
            ApplyWheelLoad(&s, 3U, 2400.0f, 12200);
        }
        ShotEventLogStep(&log, &s);
        ++ms;
    }
    ShotEventStats_s stats;
    ShotEventLogSnapshot(&log, NULL, 0U, &stats);
    assert(stats.unexpected_bites == 1U);
    assert(stats.last_unexpected_bite_ms == ms - 30U);

    /* 6. Jam with 2 retries -> fault close after 100 ms tail */
    uint32_t cmd5 = ms;
    for (int k = 0; k < 300; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms++, ang, idx);
        s.have_command = true;
        s.command_mode = 1U;
        s.tx_id = 6U;
        s.command_ms = cmd5;
        if (k < 40) s.feeder_state = 2U;
        else if (k < 80) s.feeder_state = 3U; /* retry 1 */
        else if (k < 120) s.feeder_state = 2U;
        else if (k < 160) s.feeder_state = 3U; /* retry 2 */
        else if (k < 190) s.feeder_state = 2U;
        else
        {
            s.feeder_state = 5U;
            s.feeder_fault = 64U;
        }
        s.effort = (k < 190) ? 1.0f : 0.0f;
        ShotEventLogStep(&log, &s);
    }
    n = ShotEventLogPopUnread(&log, pop, 4U);
    assert(n == 1U);
    assert(pop[0].retries == 2U);
    assert(!pop[0].has_done);
    assert(pop[0].end_state == 5U);
    assert(pop[0].feeder_fault == 64U);
}

static void TestRingWrapAndUnreadCursor(void)
{
    ShotEventLog_s log;
    ShotEventLogInit(&log);
    uint32_t ms = 1000U;
    uint32_t idx = 0U;
    float ang = 0.0f;

    for (uint32_t s_i = 1U; s_i <= 36U; ++s_i)
    {
        uint32_t cmd_ms = ms;
        ShotEventSample_s s1 = MakeIdleSample(ms++, ang, idx);
        s1.have_command = true;
        s1.command_mode = 1U;
        s1.tx_id = 100U + s_i;
        s1.command_ms = cmd_ms;
        s1.feeder_state = 2U;
        s1.disk_rate_rad_s = 5.0f;
        ShotEventLogStep(&log, &s1);

        ang += (float)SHOT_EVENT_INDEX_RAD;
        ++idx;
        ShotEventSample_s s2 = MakeIdleSample(ms++, ang, idx);
        s2.have_command = true;
        s2.command_mode = 1U;
        s2.tx_id = 100U + s_i;
        s2.command_ms = cmd_ms;
        ShotEventLogStep(&log, &s2);

        for (int w = 0; w < 405; ++w)
        {
            ShotEventSample_s sw = MakeIdleSample(ms++, ang, idx);
            sw.have_command = true;
            sw.command_mode = 1U;
            sw.tx_id = 100U + s_i;
            sw.command_ms = cmd_ms;
            ShotEventLogStep(&log, &sw);
        }
    }

    ShotEventStats_s stats;
    ShotEventRecord_s snap[SHOT_EVENT_CAPACITY];
    ShotEventLogSnapshot(&log, snap, SHOT_EVENT_CAPACITY, &stats);
    assert(stats.total_count == 36U);
    assert(stats.stored_count == SHOT_EVENT_CAPACITY);
    assert(snap[0].shot_seq == 5U);
    assert(snap[SHOT_EVENT_CAPACITY - 1U].shot_seq == 36U);

    ShotEventRecord_s unread[SHOT_EVENT_CAPACITY];
    uint32_t n = ShotEventLogPopUnread(&log, unread, SHOT_EVENT_CAPACITY);
    assert(n == SHOT_EVENT_CAPACITY);
    assert(unread[0].shot_seq == 5U);
    assert(unread[SHOT_EVENT_CAPACITY - 1U].shot_seq == 36U);
    assert(ShotEventLogPopUnread(&log, unread, SHOT_EVENT_CAPACITY) == 0U);

    assert(fabs(ShotEventModIndexRad(-0.1) - (SHOT_EVENT_INDEX_RAD - 0.1)) < 1e-6);
}

static void TestStaggeredWheelEntryAfterPriorBite(void)
{
    ShotEventLog_s log;
    ShotEventLogInit(&log);
    uint32_t ms = 2000U;
    uint32_t idx = 0U;
    float ang = 0.5f;

    /* Shot 1: normal bite, then wait 150 ms in post-done tail (< 400 ms) so Shot 2 closes it */
    uint32_t cmd1 = ms;
    for (int k = 0; k < 100; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms, ang, idx);
        s.have_command = true;
        s.command_mode = 1U;
        s.tx_id = 10U;
        s.command_ms = cmd1;
        s.feeder_state = 2U;
        s.disk_angle_rad = ang + (float)SHOT_EVENT_INDEX_RAD / 100.0f;
        s.disk_rate_rad_s = 7.0f;
        if (k >= 50 && k < 60)
        {
            ApplyWheelLoad(&s, 3U, 2400.0f, 12000);
        }
        ang = s.disk_angle_rad;
        ShotEventLogStep(&log, &s);
        ++ms;
    }
    ++idx;
    for (int k = 0; k < 150; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms++, ang, idx);
        s.have_command = true;
        s.command_mode = 1U;
        s.tx_id = 10U;
        s.command_ms = cmd1;
        ShotEventLogStep(&log, &s);
    }

    /* Shot 2: 1 wheel crosses threshold for 2 ms BEFORE the other 2 join for 5 ms */
    uint32_t cmd2 = ms;
    for (int k = 0; k < 100; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms, ang, idx);
        s.have_command = true;
        s.command_mode = 1U;
        s.tx_id = 11U;
        s.command_ms = cmd2;
        s.feeder_state = 2U;
        s.disk_angle_rad = ang + (float)SHOT_EVENT_INDEX_RAD / 100.0f;
        s.disk_rate_rad_s = 7.0f;
        if (k == 40 || k == 41)
        {
            ApplyWheelLoad(&s, 1U, 2450.0f, 11000);
        }
        else if (k >= 42 && k < 47)
        {
            ApplyWheelLoad(&s, 3U, 2350.0f, 12500);
        }
        ang = s.disk_angle_rad;
        ShotEventLogStep(&log, &s);
        ++ms;
    }
    ++idx;
    for (int k = 0; k < 410; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms++, ang, idx);
        s.have_command = true;
        s.command_mode = 1U;
        s.tx_id = 11U;
        s.command_ms = cmd2;
        ShotEventLogStep(&log, &s);
    }

    ShotEventRecord_s pop[4];
    uint32_t n = ShotEventLogPopUnread(&log, pop, 4U);
    assert(n == 2U);
    /* Shot 1 closed by new command must retain READY (1) end_state */
    assert(pop[0].tx_id == 10U);
    assert(pop[0].bite_count == 1U);
    assert(pop[0].end_state == 1U);
    /* Shot 2 staggered entry must still detect bite cleanly at cmd2 + 42 */
    assert(pop[1].tx_id == 11U);
    assert(pop[1].bite_count == 1U);
    assert(pop[1].has_bite);
    assert(pop[1].bite_ms == cmd2 + 42U);
    assert(!ShotEventLogHasBiteSince(NULL, 0U));
    assert(ShotEventLogHasBiteSince(&log, cmd2));
    assert(ShotEventLogHasBiteSince(&log, cmd2 + 42U));
    assert(!ShotEventLogHasBiteSince(&log, cmd2 + 43U));
}

static void TestStopOnBiteKeepsTailAndCatchesSecondBite(void)
{
    ShotEventLog_s log;
    ShotEventLogInit(&log);
    uint32_t ms = 5000U;
    uint32_t idx = 3U;
    float ang = 1.0f;
    uint32_t cmd_ms = ms;

    for (int k = 0; k <= 43; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms, ang, idx);
        s.have_command = true;
        s.command_mode = (k == 43) ? 0U : 1U; /* Stop-on-Bite issues FEEDER_OFF at k=43 */
        s.tx_id = (k == 43) ? 21U : 20U;
        s.command_ms = (k == 43) ? ms : cmd_ms;
        s.feeder_state = 2U; /* ADVANCE until next tick transitions to READY */
        ang += 0.01f;
        s.disk_angle_rad = ang;
        s.disk_rate_rad_s = 4.0f;
        if (k >= 40 && k <= 42)
        {
            ApplyWheelLoad(&s, 3U, 2400.0f, 12500);
        }
        ShotEventLogStep(&log, &s);
        ++ms;
    }

    float bite1_ang = ang - 0.01f; /* captured at confirmation k=42 */
    for (int k = 44; k < 460; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms, ang, idx); /* completed_indexes stays idx */
        s.have_command = true;
        s.command_mode = 0U;
        s.tx_id = 21U;
        s.command_ms = cmd_ms + 43U;
        s.feeder_state = 1U; /* READY */
        if (k >= 135 && k <= 145) /* 95 ms after 1st bite, well inside 400 ms tail */
        {
            ApplyWheelLoad(&s, 3U, 2450.0f, 12000);
        }
        ShotEventLogStep(&log, &s);
        ++ms;
    }

    ShotEventRecord_s pop[4];
    uint32_t n = ShotEventLogPopUnread(&log, pop, 4U);
    assert(n == 1U);
    assert(pop[0].tx_id == 20U);
    assert(pop[0].has_bite && pop[0].bite_ms == cmd_ms + 40U);
    assert(fabsf(pop[0].bite_angle_rad - bite1_ang) < 1e-4f);
    assert(pop[0].has_done && pop[0].done_ms == cmd_ms + 44U);
    assert(pop[0].bite_count == 2U);
    assert(pop[0].has_bite2 && pop[0].bite2_ms == cmd_ms + 135U);
    assert(pop[0].end_state == 1U);
}

static void TestPrestageKeepsPeakCleanAndStillDetectsBite(void)
{
    ShotEventLog_s log;
    ShotEventLogInit(&log);
    uint32_t ms = 8000U;
    uint32_t idx = 10U;
    float ang = 2.0f;
    uint32_t cmd_ms = ms;

    /* Shot 1: Stop-on-Bite finishes around k=44 at bite_ang. */
    for (int k = 0; k <= 43; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms, ang, idx);
        s.have_command = true;
        s.command_mode = (k == 43) ? 0U : 1U;
        s.tx_id = (k == 43) ? 31U : 30U;
        s.command_ms = (k == 43) ? ms : cmd_ms;
        s.feeder_state = 2U;
        ang += 0.01f;
        s.disk_angle_rad = ang;
        s.disk_rate_rad_s = 6.5f;
        s.effort = 0.55f;
        if (k >= 40 && k <= 42)
        {
            ApplyWheelLoad(&s, 3U, 2400.0f, 12500);
        }
        ShotEventLogStep(&log, &s);
        ++ms;
    }

    float end_ang = ang;
    /* Brake window (120 ms) + Pre-stage (+0.56 rad over 220 ms), still inside 400 ms tail. */
    for (int k = 44; k < 460; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms, ang, idx);
        s.have_command = true;
        s.command_mode = 0U;
        s.tx_id = 31U;
        s.command_ms = cmd_ms + 43U;
        s.feeder_state = 1U;
        if (k >= 164 && k < 384)
        {
            s.prestage_active = true;
            ang += 0.56f / 220.0f;
            s.disk_angle_rad = ang;
            s.disk_rate_rad_s = 9.0f;
            s.effort = 0.90f;
        }
        ShotEventLogStep(&log, &s);
        ++ms;
    }

    /* Shot 2 starts from the pre-staged angle. */
    ShotEventSample_s s2 = MakeIdleSample(ms++, ang, idx);
    s2.have_command = true;
    s2.command_mode = 1U;
    s2.tx_id = 32U;
    s2.command_ms = ms - 1U;
    s2.feeder_state = 2U;
    ShotEventLogStep(&log, &s2);
    for (int k = 0; k < 420; ++k)
    {
        ShotEventSample_s sc = MakeIdleSample(ms++, ang, idx);
        sc.have_command = true;
        sc.command_mode = 1U;
        sc.tx_id = 32U;
        sc.command_ms = s2.command_ms;
        sc.feeder_state = 1U;
        ShotEventLogStep(&log, &sc);
    }

    ShotEventRecord_s pop[4];
    uint32_t n = ShotEventLogPopUnread(&log, pop, 4U);
    assert(n == 2U);
    assert(pop[0].tx_id == 30U);
    assert(pop[0].bite_count == 1U);
    assert(fabsf(pop[0].max_angle_rad - end_ang) < 1e-4f);
    assert(fabsf(pop[0].rate_pk - 6.5f) < 1e-4f);
    assert(fabsf(pop[0].eff_pk - 0.55f) < 1e-4f);
    assert(pop[1].tx_id == 32U);
    assert(fabsf(pop[1].park_angle_rad - (end_ang + 0.56f)) < 2e-3f);

    /* Now verify an unexpected wheel bite during prestage_active is NOT masked. */
    cmd_ms = ms;
    ang = 4.0f;
    for (int k = 0; k <= 43; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms, ang, idx);
        s.have_command = true;
        s.command_mode = (k == 43) ? 0U : 1U;
        s.tx_id = (k == 43) ? 41U : 40U;
        s.command_ms = (k == 43) ? ms : cmd_ms;
        s.feeder_state = 2U;
        ang += 0.01f;
        s.disk_angle_rad = ang;
        s.disk_rate_rad_s = 6.5f;
        if (k >= 40 && k <= 42)
        {
            ApplyWheelLoad(&s, 3U, 2400.0f, 12500);
        }
        ShotEventLogStep(&log, &s);
        ++ms;
    }
    for (int k = 44; k < 460; ++k)
    {
        ShotEventSample_s s = MakeIdleSample(ms, ang, idx);
        s.have_command = true;
        s.command_mode = 0U;
        s.tx_id = 41U;
        s.command_ms = cmd_ms + 43U;
        s.feeder_state = 1U;
        if (k >= 164 && k < 300)
        {
            s.prestage_active = true;
            ang += 0.002f;
            s.disk_angle_rad = ang;
            if (k >= 180 && k <= 185)
            {
                ApplyWheelLoad(&s, 3U, 2450.0f, 12000);
            }
        }
        ShotEventLogStep(&log, &s);
        ++ms;
    }
    n = ShotEventLogPopUnread(&log, pop, 4U);
    assert(n == 1U);
    assert(pop[0].tx_id == 40U);
    assert(pop[0].bite_count == 2U);
    assert(pop[0].has_bite2 && pop[0].bite2_ms == cmd_ms + 180U);
}

int main(void)
{
    TestNormalAndDelayedAndDryAndDouble();
    TestRingWrapAndUnreadCursor();
    TestStaggeredWheelEntryAfterPriorBite();
    TestStopOnBiteKeepsTailAndCatchesSecondBite();
    TestPrestageKeepsPeakCleanAndStillDetectsBite();
    printf("test_shot_event_log: ALL PASSED\n");
    return 0;
}

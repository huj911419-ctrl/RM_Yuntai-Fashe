#include "friction_remote.h"
#include "friction_remote_config.h"
#include "dbus_fixture.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const FrictionRemoteConfig_s config = FRICTION_REMOTE_CONFIG;
static void Frame(FrictionRemote_s *remote, uint8_t s1, uint8_t s2, uint16_t vertical, uint32_t time)
{
    uint8_t frame[18];
    DbusFixture(frame, s1, s2, vertical);
    for (unsigned i = 0U; i < 18U; ++i)
    {
        FrictionRemotePush(remote, frame[i], time);
    }
}
static FrictionRemoteRequest_s Take(FrictionRemote_s *remote, uint32_t time)
{
    FrictionRemoteRequest_s request;
    FrictionRemoteTake(remote, time, &request);
    return request;
}
static void Init(FrictionRemote_s *remote)
{
    assert(FrictionRemoteInit(remote, &config));
    FrictionRemotePush(remote, 0U, 0U);
}
int main(void)
{
    FrictionRemote_s remote;
    const uint8_t s1_values[3] = {2U, 3U, 1U}; /* down, middle, up */
    const uint8_t s2_values[3] = {2U, 3U, 1U}; /* down, middle, up */
    const float expected[3][3] = {
        {0.0f, 5000.0f, 5500.0f},   /* S1 down (manual stop/run) */
        {6000.0f, 6500.0f, 7000.0f},/* S1 middle (manual) */
        {5000.0f, 5500.0f, 6000.0f} /* S1 up (auto-aim) */
    };
    const uint8_t expected_group[3][3] = {
        {0U, 3U, 3U},
        {1U, 1U, 1U},
        {2U, 2U, 2U}
    };
    const uint8_t expected_gear[3][3] = {
        {0U, 8U, 9U},
        {1U, 2U, 3U},
        {4U, 5U, 6U}
    };
    const uint16_t sticks[3] = {364U, 1024U, 1684U};

    /* Every non-STOP cell at startup (including S1=down, S2=middle/up) must wait for (down, down). */
    for (unsigned r = 0U; r < 3U; ++r)
    {
        for (unsigned c = 0U; c < 3U; ++c)
        {
            if (r == 0U && c == 0U)
            {
                continue;
            }
            Init(&remote);
            Frame(&remote, s1_values[r], s2_values[c], 1024U, 10U);
            assert(!Take(&remote, 10U).run && remote.status.needs_off);
        }
    }

    Init(&remote);
    uint32_t time = 10U;
    /* Only (S1=down, S2=down) unlocks; sticks are irrelevant. */
    Frame(&remote, 2U, 2U, 1684U, time);
    assert(Take(&remote, time).qualified_off && !remote.status.needs_off);
    assert(remote.status.group == 0U && remote.status.gear == 0U && remote.status.target_rpm == 0.0f);
    time += 10U;

    /* Verify all 9 (S1, S2) combinations across all stick positions. */
    for (unsigned r = 0U; r < 3U; ++r)
    {
        for (unsigned c = 0U; c < 3U; ++c)
        {
            for (unsigned stick = 0U; stick < 3U; ++stick)
            {
                Frame(&remote, s1_values[r], s2_values[c], sticks[stick], time);
                FrictionRemoteRequest_s request = Take(&remote, time);
                assert(request.new_frame && request.received_ms == time);
                if (expected[r][c] == 0.0f)
                {
                    assert(!request.run && request.qualified_off && request.target_rpm == 0.0f);
                }
                else
                {
                    assert(request.run && !request.qualified_off && request.target_rpm == expected[r][c]);
                }
                assert(remote.status.group == expected_group[r][c]);
                assert(remote.status.gear == expected_gear[r][c]);
                assert(remote.status.selected_rpm == expected[r][c]);
                time += 10U;
            }
        }
    }

    /* Timeout, reconnect, batched STOP, invalidate, disarm, and stale STOP checks. */
    Frame(&remote, 2U, 2U, 1024U, time);
    assert(Take(&remote, time).qualified_off);
    time += 10U;
    Frame(&remote, 1U, 1U, 1024U, time);
    assert(Take(&remote, time).target_rpm == 6000.0f);
    uint32_t received = time;
    assert(!Take(&remote, received + 1U).new_frame); /* No invented keepalive. */
    assert(Take(&remote, received + 100U).run);
    assert(Take(&remote, received + 101U).stop_requested && remote.status.needs_off);
    time = received + 110U;
    Frame(&remote, 2U, 3U, 1024U, time);
    assert(!Take(&remote, time).run && remote.status.needs_off); /* (down, middle) cannot unlock. */
    Frame(&remote, 2U, 2U, 1684U, time + 10U);
    assert(Take(&remote, time + 10U).qualified_off);
    Frame(&remote, 2U, 3U, 1024U, time + 20U);
    assert(Take(&remote, time + 20U).run && Take(&remote, time + 20U).target_rpm == 5000.0f);
    Frame(&remote, 2U, 1U, 1024U, time + 25U);
    assert(Take(&remote, time + 25U).target_rpm == 5500.0f);
    Frame(&remote, 2U, 2U, 364U, time + 30U);
    Frame(&remote, 3U, 1U, 1024U, time + 40U);
    FrictionRemoteRequest_s request = Take(&remote, time + 40U);
    assert(request.stop_requested && !request.run); /* STOP survives one input batch. */
    Frame(&remote, 3U, 1U, 1024U, time + 50U);
    assert(Take(&remote, time + 50U).target_rpm == 7000.0f);
    FrictionRemoteInvalidate(&remote);
    Frame(&remote, 3U, 1U, 1024U, time + 60U);
    assert(!Take(&remote, time + 60U).run);
    Frame(&remote, 2U, 2U, 1684U, time + 70U);
    Take(&remote, time + 70U);
    Frame(&remote, 1U, 3U, 1024U, time + 80U);
    assert(Take(&remote, time + 80U).target_rpm == 5500.0f);
    FrictionRemoteDisarm(&remote);
    Frame(&remote, 1U, 3U, 1024U, time + 90U);
    assert(!Take(&remote, time + 90U).run);
    Frame(&remote, 2U, 2U, 1024U, time + 100U);
    assert(!Take(&remote, time + 201U).qualified_off); /* Stale STOP cannot arm. */

    /* Timer wrap-around and invalid S1/S2 handling. */
    Init(&remote);
    Frame(&remote, 2U, 2U, 1684U, UINT32_MAX - 20U);
    Take(&remote, UINT32_MAX - 20U);
    Frame(&remote, 3U, 3U, 1024U, UINT32_MAX - 10U);
    assert(Take(&remote, 5U).target_rpm == 6500.0f);
    Frame(&remote, 2U, 0U, 1024U, 15U);
    assert(!Take(&remote, 15U).run && remote.status.group == 0U && remote.status.needs_off);
    Frame(&remote, 0U, 1U, 1024U, 20U);
    Frame(&remote, 3U, 1U, 1024U, 30U);
    assert(!Take(&remote, 30U).run && remote.status.needs_off);

    /* Config validation including stop_s2 rules. */
    FrictionRemoteConfig_s bad = config;
    bad.max_rpm = NAN;
    assert(!FrictionRemoteInit(&remote, &bad));
    bad = config;
    bad.channel = 4U;
    assert(!FrictionRemoteInit(&remote, &bad));
    bad = config;
    bad.low_s1 = bad.stop_s1;
    assert(!FrictionRemoteInit(&remote, &bad));
    bad = config;
    bad.gear_s2[2] = bad.gear_s2[0];
    assert(!FrictionRemoteInit(&remote, &bad));
    bad = config;
    bad.gear_rpm[1][2] = 7001.0f;
    assert(!FrictionRemoteInit(&remote, &bad));
    bad.gear_rpm[1][2] = NAN;
    assert(!FrictionRemoteInit(&remote, &bad));
    bad.gear_rpm[1][2] = 0.0f;
    assert(!FrictionRemoteInit(&remote, &bad));
    bad = config;
    bad.stop_s2 = 4U;
    assert(!FrictionRemoteInit(&remote, &bad));
    bad = config;
    bad.stop_group_rpm[0] = 5000.0f; /* Stop slot must be 0. */
    assert(!FrictionRemoteInit(&remote, &bad));
    bad = config;
    bad.stop_group_rpm[1] = 0.0f; /* Non-stop slot must be > 0. */
    assert(!FrictionRemoteInit(&remote, &bad));
    bad = config;
    bad.stop_group_rpm[2] = 7001.0f;
    assert(!FrictionRemoteInit(&remote, &bad));

    /* Legacy stop_s2=0 mode still stops on any S2 when S1==stop_s1. */
    FrictionRemoteConfig_s legacy = {
        .timeout_ms = 100U, .max_rpm = 7000.0f,
        .gear_rpm = {{6000.0f, 6000.0f, 6000.0f}, {6000.0f, 6500.0f, 7000.0f}},
        .gear_s2 = {2U, 3U, 1U},
        .stop_s1 = 1U, .low_s1 = 3U, .high_s1 = 2U,
        .channel = 1U, .direction = -1,
        .stop_s2 = 0U
    };
    assert(FrictionRemoteInit(&remote, &legacy));
    FrictionRemotePush(&remote, 0U, 0U);
    for (unsigned i = 0U; i < 3U; ++i)
    {
        Frame(&remote, 1U, legacy.gear_s2[i], 1684U, 10U + i * 10U);
        assert(Take(&remote, 10U + i * 10U).qualified_off);
    }
    Frame(&remote, 2U, 3U, 364U, 40U);
    assert(Take(&remote, 40U).target_rpm == 6500.0f);
    puts("PASS: 3x3 switch matrix, (down,down) unlock, manual/auto-aim groups, loss/error rearm, batched STOP, stale input, wrap, config validation and legacy stop_s2=0");
    return 0;
}

#include "gimbal_remote.h"
#include "gimbal_control.h"
#include "gimbal_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum
{
    SWITCH_UP = 1U,
    SWITCH_DOWN = 2U,
    SWITCH_MIDDLE = 3U,
    STICK_CENTER = 1024U,
    STICK_MIN = 364U,
    STICK_MAX = 1684U,
    STICK_DEADBAND = 80U
};

static void RemoteBytes(GimbalRemote_s *remote, uint32_t now, uint8_t s1, uint8_t s2,
                        uint16_t yaw, uint16_t pitch, unsigned length)
{
    uint64_t bits = (uint64_t)yaw | ((uint64_t)pitch << 11) |
                    ((uint64_t)STICK_CENTER << 22) | ((uint64_t)STICK_CENTER << 33) |
                    ((uint64_t)s2 << 44) | ((uint64_t)s1 << 46);
    for (unsigned i = 0U; i < length; ++i)
    {
        GimbalRemoteReceiveByte(remote, i < 6U ? (uint8_t)(bits >> (8U * i)) : 0U, now);
    }
}

static GimbalCommand_s Frame(GimbalRemote_s *remote, uint32_t now, uint8_t s1, uint8_t s2,
                            uint16_t yaw, uint16_t pitch)
{
    RemoteBytes(remote, now, s1, s2, yaw, pitch, DBUS_FRAME_SIZE);
    return GimbalRemoteTakeCommand(remote, now);
}

static void CenteredRearm(GimbalRemote_s *remote, uint32_t now, uint8_t axes)
{
    GimbalCommand_s command = Frame(remote, now, axes, SWITCH_DOWN, STICK_CENTER, STICK_CENTER);
    assert(command.valid && !command.arm && command.stop_requested);
    command = Frame(remote, now + 10U, axes, SWITCH_UP, STICK_CENTER, STICK_CENTER);
    assert(command.valid && command.arm && !command.stop_requested);
    assert(command.rate_rad_s == 0.0f && !remote->status.needs_off);
}

static void TestRemoteMapping(void)
{
    GimbalRemoteConfig_s config = GIMBAL_REMOTE_CONFIG;
    config.max_rate_rad_s = 2.0f;
    config.yaw_direction = -1;
    GimbalRemote_s remote;
    GimbalRemote_s other;
    assert(GimbalRemoteInit(&remote, &config));
    config.yaw_direction = 1;
    assert(GimbalRemoteInit(&other, &config));
    assert(!GimbalRemoteTakeCommand(&remote, 0U).valid);
    (void)Frame(&remote, 0U, SWITCH_DOWN, SWITCH_UP, STICK_CENTER, STICK_CENTER);
    GimbalCommand_s command = Frame(&remote, 10U, SWITCH_DOWN, SWITCH_UP, STICK_CENTER, STICK_CENTER);
    assert(remote.status.online && remote.status.needs_off && !command.valid);
    CenteredRearm(&remote, 20U, SWITCH_DOWN);
    assert(remote.status.axis_mask == GIMBAL_REMOTE_AXIS_BOTH && remote.status.yaw_selected);
    const uint16_t inside[] = {STICK_CENTER, STICK_CENTER - STICK_DEADBAND, STICK_CENTER + STICK_DEADBAND};
    for (unsigned i = 0U; i < sizeof(inside) / sizeof(inside[0]); ++i)
    {
        command = Frame(&remote, 40U + i * 10U, SWITCH_DOWN, SWITCH_UP, inside[i], STICK_CENTER);
        assert(command.valid && command.rate_rad_s == 0.0f && remote.status.sticks_centered);
    }
    command = Frame(&remote, 70U, SWITCH_DOWN, SWITCH_UP, STICK_CENTER + STICK_DEADBAND + 1U, STICK_CENTER);
    assert(fabsf(command.rate_rad_s + 2.0f / 580.0f) < 0.000001f);
    command = Frame(&remote, 80U, SWITCH_DOWN, SWITCH_UP, STICK_CENTER - STICK_DEADBAND - 1U, STICK_CENTER);
    assert(fabsf(command.rate_rad_s - 2.0f / 580.0f) < 0.000001f);
    command = Frame(&remote, 90U, SWITCH_DOWN, SWITCH_UP, STICK_MAX, STICK_MAX);
    assert(command.valid && command.rate_rad_s == -2.0f && remote.status.stick == 1.0f);
    assert(!remote.status.sticks_centered); /* Vertical stick is not a Yaw target once armed. */
    command = Frame(&remote, 100U, SWITCH_DOWN, SWITCH_UP, STICK_MIN, STICK_MIN);
    assert(command.valid && command.rate_rad_s == 2.0f);
    assert(remote.config.yaw_direction == -1); /* Copied config and independent instances. */
    assert(!GimbalRemoteTakeCommand(&other, 100U).valid);

    uint32_t sequence = command.sequence;
    command = GimbalRemoteTakeCommand(&remote, 200U);
    assert(command.valid && command.received_ms == 100U && command.sequence == sequence);
    command = GimbalRemoteTakeCommand(&remote, 201U);
    assert(!command.valid && command.received_ms == 100U && remote.status.needs_off);
    command = Frame(&remote, 210U, SWITCH_DOWN, SWITCH_UP, STICK_CENTER, STICK_CENTER);
    assert(!command.valid && remote.status.online); /* Fresh RUN cannot rearm. */
    CenteredRearm(&remote, 220U, SWITCH_DOWN);
    RemoteBytes(&remote, 240U, SWITCH_DOWN, SWITCH_DOWN, STICK_CENTER, STICK_CENTER, DBUS_FRAME_SIZE);
    RemoteBytes(&remote, 250U, SWITCH_DOWN, SWITCH_UP, STICK_CENTER, STICK_CENTER, DBUS_FRAME_SIZE);
    command = GimbalRemoteTakeCommand(&remote, 250U);
    assert(command.valid && command.arm && command.stop_requested); /* OFF survives the batch. */
    assert(!GimbalRemoteTakeCommand(&remote, 250U).stop_requested);
    RemoteBytes(&remote, 260U, 0U, SWITCH_UP, STICK_CENTER, STICK_CENTER, DBUS_FRAME_SIZE);
    command = Frame(&remote, 270U, SWITCH_DOWN, SWITCH_UP, STICK_CENTER, STICK_CENTER);
    assert(!command.valid && command.stop_requested && remote.status.needs_off);
    CenteredRearm(&remote, 280U, SWITCH_DOWN);
    GimbalRemoteInvalidate(&remote);
    command = GimbalRemoteTakeCommand(&remote, 292U);
    assert(!command.valid && command.stop_requested);
    command = Frame(&remote, 300U, SWITCH_DOWN, SWITCH_UP, STICK_CENTER, STICK_CENTER);
    assert(!command.valid);
    CenteredRearm(&remote, 310U, SWITCH_DOWN);
    assert(!GimbalRemoteTakeCommand(&remote, 319U).valid); /* Future RX timestamp. */

    assert(GimbalRemoteInit(&remote, &config));
    (void)Frame(&remote, UINT32_MAX - 40U, SWITCH_DOWN, SWITCH_DOWN, STICK_CENTER, STICK_CENTER);
    CenteredRearm(&remote, UINT32_MAX - 30U, SWITCH_DOWN);
    command = Frame(&remote, UINT32_MAX - 10U, SWITCH_DOWN, SWITCH_UP, STICK_MAX, STICK_CENTER);
    assert(command.valid && command.rate_rad_s == 2.0f);
    assert(GimbalRemoteTakeCommand(&remote, 0U).valid);
    assert(!GimbalRemoteTakeCommand(&remote, 100U).valid);
}

static void TestModeAndAxisChanges(void)
{
    GimbalRemoteConfig_s config = GIMBAL_REMOTE_CONFIG;
    GimbalRemote_s remote;
    assert(GimbalRemoteInit(&remote, &config));
    (void)Frame(&remote, 0U, SWITCH_UP, SWITCH_DOWN, STICK_CENTER, STICK_CENTER);
    CenteredRearm(&remote, 10U, SWITCH_UP);
    GimbalCommand_s command = Frame(&remote, 30U, SWITCH_UP, SWITCH_MIDDLE, STICK_CENTER, STICK_CENTER);
    assert(!command.valid && !command.arm && command.stop_requested && command.rate_rad_s == 0.0f);
    assert(remote.status.mode == GIMBAL_REMOTE_HOLD && !remote.status.mode_supported && remote.status.needs_off);
    command = Frame(&remote, 40U, SWITCH_UP, SWITCH_UP, STICK_CENTER, STICK_CENTER);
    assert(!command.valid); /* Unsupported HOLD never substitutes for OFF consent. */
    CenteredRearm(&remote, 50U, SWITCH_UP);
    RemoteBytes(&remote, 70U, SWITCH_DOWN, SWITCH_UP, STICK_CENTER, STICK_CENTER, DBUS_FRAME_SIZE);
    command = Frame(&remote, 80U, SWITCH_UP, SWITCH_UP, STICK_CENTER, STICK_CENTER);
    assert(!command.valid && command.stop_requested); /* Axis switch and switch-back in one batch. */
    CenteredRearm(&remote, 90U, SWITCH_DOWN);
    command = Frame(&remote, 110U, SWITCH_MIDDLE, SWITCH_UP, STICK_MAX, STICK_CENTER);
    assert(!command.valid && !command.arm && command.rate_rad_s == 0.0f);
    assert(remote.status.axis_mask == GIMBAL_REMOTE_AXIS_PITCH && !remote.status.yaw_selected);
    command = Frame(&remote, 120U, SWITCH_MIDDLE, SWITCH_DOWN, STICK_CENTER, STICK_CENTER);
    assert(!command.valid && remote.status.needs_off); /* Pitch OFF cannot arm the Yaw selection. */
    command = Frame(&remote, 130U, SWITCH_UP, SWITCH_UP, STICK_CENTER, STICK_CENTER);
    assert(!command.valid);
    CenteredRearm(&remote, 140U, SWITCH_UP);

    command = Frame(&remote, 160U, SWITCH_UP, SWITCH_DOWN, STICK_CENTER, STICK_MAX);
    assert(!command.valid && remote.status.needs_off);
    command = Frame(&remote, 170U, SWITCH_UP, SWITCH_UP, STICK_CENTER, STICK_CENTER);
    assert(!command.valid); /* OFF must be observed with both sticks centered. */
    command = Frame(&remote, 180U, SWITCH_UP, SWITCH_DOWN, STICK_CENTER, STICK_CENTER);
    assert(command.valid);
    command = Frame(&remote, 190U, SWITCH_UP, SWITCH_UP, STICK_CENTER, STICK_MAX);
    assert(!command.valid && remote.status.needs_off); /* Non-Yaw stick also gates initial arming. */
    command = Frame(&remote, 200U, SWITCH_UP, SWITCH_UP, STICK_CENTER, STICK_CENTER);
    assert(!command.valid); /* Centering while still ON does not rearm. */
    CenteredRearm(&remote, 210U, SWITCH_UP);
    (void)Frame(&remote, 230U, SWITCH_UP, SWITCH_DOWN, STICK_CENTER, STICK_CENTER);
    command = Frame(&remote, 240U, SWITCH_UP, SWITCH_UP, STICK_MAX, STICK_CENTER);
    assert(!command.valid && remote.status.needs_off);
    CenteredRearm(&remote, 250U, SWITCH_UP);
}

static void TestPartialFramesAndLease(void)
{
    GimbalRemoteConfig_s config = GIMBAL_REMOTE_CONFIG;
    GimbalRemote_s remote;
    assert(GimbalRemoteInit(&remote, &config));
    (void)Frame(&remote, 0U, SWITCH_UP, SWITCH_DOWN, STICK_CENTER, STICK_CENTER);
    CenteredRearm(&remote, 10U, SWITCH_UP);
    GimbalCommand_s command = Frame(&remote, 30U, SWITCH_UP, SWITCH_UP, STICK_MAX, STICK_CENTER);
    uint32_t sequence = command.sequence;
    RemoteBytes(&remote, 40U, SWITCH_UP, SWITCH_UP, STICK_CENTER, STICK_CENTER, 7U);
    command = GimbalRemoteTakeCommand(&remote, 40U);
    assert(command.valid && !command.stop_requested && command.rate_rad_s == 1.0f);
    assert(command.received_ms == 30U && command.sequence == sequence);
    RemoteBytes(&remote, 130U, SWITCH_UP, SWITCH_UP, STICK_CENTER, STICK_CENTER, 7U);
    assert(GimbalRemoteTakeCommand(&remote, 130U).valid);
    assert(!GimbalRemoteTakeCommand(&remote, 131U).valid);
    command = Frame(&remote, 140U, SWITCH_UP, SWITCH_UP, STICK_CENTER, STICK_CENTER);
    assert(!command.valid && remote.status.needs_off);
    CenteredRearm(&remote, 150U, SWITCH_UP);
    /* No TakeCommand in the gap: the receive path must still revoke old consent. */
    command = Frame(&remote, 270U, SWITCH_UP, SWITCH_UP, STICK_CENTER, STICK_CENTER);
    assert(!command.valid && command.stop_requested && remote.status.online);
    CenteredRearm(&remote, 280U, SWITCH_UP);
    RemoteBytes(&remote, 300U, SWITCH_UP, 0U, STICK_CENTER, STICK_CENTER, DBUS_FRAME_SIZE);
    RemoteBytes(&remote, 310U, SWITCH_UP, SWITCH_DOWN, STICK_CENTER, STICK_CENTER, 7U);
    assert(!GimbalRemoteTakeCommand(&remote, 310U).valid); /* Partial OFF cannot revive invalid input. */
}

static void TestBadConfiguration(void)
{
    GimbalRemoteConfig_s config = GIMBAL_REMOTE_CONFIG;
    GimbalRemote_s remote;
    config.deadband = 1.0f;
    assert(!GimbalRemoteInit(&remote, &config));
    assert(!GimbalRemoteTakeCommand(&remote, 0U).valid);
    config.deadband = GIMBAL_STICK_DEADBAND;
    config.yaw_channel = DBUS_CHANNEL_COUNT;
    assert(!GimbalRemoteInit(&remote, &config));
    config.yaw_channel = GIMBAL_YAW_CHANNEL;
    config.center_channel = config.yaw_channel;
    assert(!GimbalRemoteInit(&remote, &config));
    config.center_channel = GIMBAL_CENTER_CHANNEL;
    config.manual_s2_value = config.off_s2_value;
    assert(!GimbalRemoteInit(&remote, &config));
    config.manual_s2_value = GIMBAL_REMOTE_MANUAL_S2;
    config.axis_mask_s1[0] = 0U;
    assert(!GimbalRemoteInit(&remote, &config));
    config.axis_mask_s1[0] = config.axis_mask_s1[1];
    assert(!GimbalRemoteInit(&remote, &config));
    config.axis_mask_s1[0] = GIMBAL_REMOTE_AXIS_YAW;
    config.yaw_direction = 0;
    assert(!GimbalRemoteInit(&remote, &config));
    assert(!GimbalRemoteInit(&remote, NULL));
    assert(!GimbalRemoteInit(NULL, &config));
    assert(!GimbalRemoteTakeCommand(NULL, 0U).valid);
}

/* Only the external CAN device is faked. All command, limit, authorization and
 * DM handshake logic is the production implementation, with no state seeding. */
typedef struct
{
    uint32_t now;
    DmCanFrame_s reply;
    bool pending;
    bool on;
} Drive_s;

static bool Send(void *context, const DmCanFrame_s *frame)
{
    Drive_s *drive = context;
    drive->reply = (DmCanFrame_s){.id = 0x10U, .length = 8U, .received_ms = drive->now};
    drive->pending = true;
    if (frame->id == 0x7FFU)
    {
        memcpy(drive->reply.data, frame->data, frame->length);
        drive->reply.data[4] = frame->data[3] == 7U ? 0x10U : 3U;
    }
    else
    {
        if (frame->length == 8U)
        {
            drive->on = frame->data[7] == 0xFCU;
        }
        drive->reply.data[0] = drive->on ? 0x10U : 0U;
        drive->reply.data[1] = 0x80U;
        drive->reply.data[3] = 0x80U;
        drive->reply.data[6] = 25U;
        drive->reply.data[7] = 25U;
    }
    return true;
}

static void Cycle(GimbalControl_s *control, Drive_s *drive, const GimbalCommand_s *command)
{
    if (drive->pending)
    {
        GimbalControlReceiveCan(control, &drive->reply, drive->now);
        drive->pending = false;
    }
    GimbalControlStep(control, command, drive->now, true);
    drive->now += 2U;
}

static void FreshCycles(GimbalControl_s *control, Drive_s *drive, GimbalCommand_s *command,
                        unsigned count)
{
    for (unsigned i = 0U; i < count; ++i)
    {
        command->received_ms = drive->now;
        ++command->sequence;
        Cycle(control, drive, command);
    }
}

static void Rearm(GimbalControl_s *control, Drive_s *drive, GimbalCommand_s *command)
{
    *command = (GimbalCommand_s){.valid = true};
    FreshCycles(control, drive, command, 20U);
    command->arm = true;
    FreshCycles(control, drive, command, 20U);
    assert(control->status.enabled && drive->on);
}

static void TestSourceIndependentControl(uint32_t start)
{
    GimbalControlConfig_s config =
    {
        .motor = GIMBAL_DM_CONFIG,
        .yaw = GIMBAL_YAW_RATE_CONFIG,
        .command_timeout_ms = 100U
    };
    config.motor.power_up_ms = 0U;
    GimbalControl_s control;
    Drive_s drive = {.now = start};
    assert(GimbalControlInit(&control, &config, Send, &drive, start));
    GimbalCommand_s command = {.valid = true, .arm = true};
    FreshCycles(&control, &drive, &command, 150U);
    assert(control.status.motor_state == DM_VELOCITY_READY && !control.status.enabled);
    Rearm(&control, &drive, &command);
    command.rate_rad_s = 0.4f;
    FreshCycles(&control, &drive, &command, 20U);
    assert(control.status.target_rad_s == 0.4f && control.status.reference_rad_s > 0.0f);
    for (unsigned i = 0U; i < 51U; ++i)
    {
        Cycle(&control, &drive, &command); /* Re-reading the same request is not a renewal. */
    }
    assert(!control.status.command_online && !control.status.enabled);
    assert(control.status.inhibit & YAW_INHIBIT_COMMAND);
    FreshCycles(&control, &drive, &command, 20U);
    assert(!control.status.enabled); /* Fresh RUN alone cannot restore authorization. */
    Rearm(&control, &drive, &command);
    command.stop_requested = true;
    FreshCycles(&control, &drive, &command, 1U);
    assert(!control.status.enabled);
    command.stop_requested = false;
    FreshCycles(&control, &drive, &command, 20U);
    assert(!control.status.enabled);
    Rearm(&control, &drive, &command);
    command.received_ms = drive.now + 1U;
    Cycle(&control, &drive, &command);
    assert(!control.status.command_online && !control.status.enabled);
    const float bad_rates[] = {NAN, INFINITY, -INFINITY, 1.01f, -1.01f};
    for (unsigned i = 0U; i < sizeof(bad_rates) / sizeof(bad_rates[0]); ++i)
    {
        Rearm(&control, &drive, &command);
        command.rate_rad_s = bad_rates[i];
        FreshCycles(&control, &drive, &command, 1U);
        assert(!control.status.enabled && control.status.reference_rad_s == 0.0f);
        assert(control.status.inhibit & YAW_INHIBIT_RATE);
    }
    Rearm(&control, &drive, &command);
    Cycle(&control, &drive, NULL);
    assert(!control.status.command_online && !control.status.enabled);
}

int main(void)
{
    TestRemoteMapping();
    TestModeAndAxisChanges();
    TestPartialFramesAndLease();
    TestBadConfiguration();
    TestSourceIndependentControl(0U);
    TestSourceIndependentControl(UINT32_MAX - 100U);
    puts("gimbal commands: source mapping, retained stops, original lease and protocol-independent control passed");
    return 0;
}

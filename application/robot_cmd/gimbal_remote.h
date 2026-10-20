#ifndef GIMBAL_REMOTE_H
#define GIMBAL_REMOTE_H

#include "dbus_input.h"
#include "gimbal_command.h"

typedef enum
{
    GIMBAL_REMOTE_OFF,
    GIMBAL_REMOTE_HOLD,
    GIMBAL_REMOTE_MANUAL
} GimbalRemoteMode_e;

enum
{
    GIMBAL_REMOTE_AXIS_YAW = 1U,
    GIMBAL_REMOTE_AXIS_PITCH = 2U,
    GIMBAL_REMOTE_AXIS_BOTH = GIMBAL_REMOTE_AXIS_YAW | GIMBAL_REMOTE_AXIS_PITCH
};

typedef struct
{
    uint32_t timeout_ms;
    float max_rate_rad_s;  /* Motor-side full-stick speed, > 0. */
    float deadband;        /* Normalized stick range [0, 1). */
    uint8_t yaw_channel;
    uint8_t center_channel; /* Other right-stick channel, checked only at arming. */
    uint8_t off_s2_value;   /* Three distinct DBUS wire values, 1..3. */
    uint8_t hold_s2_value;
    uint8_t manual_s2_value;
    uint8_t axis_mask_s1[3]; /* Indexed by S1 wire value minus one; masks 1..3. */
    int8_t yaw_direction;  /* +1 or -1. */
} GimbalRemoteConfig_s;

typedef struct
{
    DbusInput_s input;
    float stick;          /* Raw normalized channel before direction/deadband. */
    GimbalRemoteMode_e mode;
    uint8_t axis_mask;     /* Requested axes; this producer executes Yaw only. */
    bool online;
    bool arm_switch;      /* Raw manual-mode selection, not motor authorization. */
    bool sticks_centered;
    bool yaw_selected;
    bool mode_supported;  /* HOLD is reported, but never converted to a RUN/OFF consent. */
    bool needs_off;        /* Input-side centered OFF required; actuator gates are separate. */
} GimbalRemoteStatus_s;

typedef struct
{
    GimbalRemoteConfig_s config;
    DbusDecoder_s decoder;
    GimbalRemoteStatus_s status;
    GimbalRemoteMode_e previous_mode;
    uint8_t previous_axes;
    bool configured;
    bool stop_pending;
    bool needs_off;
} GimbalRemote_s;

/** Pure C command producer; no motor, HAL, RTOS, heap or global state.
 * Caller owns storage and serializes operations in the composition task.
 * Config is copied; initialize only while the controlled subsystem is stopped.
 * Invalid config returns false and produces invalid zero-speed requests.
 * S1 selects requested axes; S2 selects OFF/HOLD/MANUAL. Only Yaw velocity
 * is implemented. HOLD or Pitch-only requests revoke input consent. Both-axis
 * selection permits the implemented Yaw axis, without generating Pitch output.
 * Startup, input loss, axis changes and displaced-stick enable require a fresh
 * centered OFF, then centered MANUAL. This does not grant actuator permission. */
bool GimbalRemoteInit(GimbalRemote_s *remote, const GimbalRemoteConfig_s *config);
/** Feed ordered bytes with their ORIGINAL RX timestamps after draining the port. */
void GimbalRemoteReceiveByte(GimbalRemote_s *remote, uint8_t byte, uint32_t received_ms);
/** Call on transport loss, AFTER the adapter has dropped queued data. */
void GimbalRemoteInvalidate(GimbalRemote_s *remote);
/** Build one request and consume the pending stop flag. Call exactly once per
 * control iteration, then deliver it to GimbalControlStep in that iteration.
 * now_ms must be sampled after draining RX. Repeated calls never renew the
 * original frame timestamp. status is an owner-task diagnostic view. */
GimbalCommand_s GimbalRemoteTakeCommand(GimbalRemote_s *remote, uint32_t now_ms);

#endif

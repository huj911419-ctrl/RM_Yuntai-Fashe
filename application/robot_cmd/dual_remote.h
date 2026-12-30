/** @file dual_remote.h
 * @brief DBUS command producer for the candidate dual-axis controller. */
#ifndef DUAL_REMOTE_H
#define DUAL_REMOTE_H
#include "dbus_input.h"
#include "dual_gimbal_types.h"

typedef struct
{
    float deadband;
    float expo;
    float max_rate_rad_s[GIMBAL_AXES];
    int8_t direction[GIMBAL_AXES];
    uint8_t channel[GIMBAL_AXES];
    uint32_t timeout_ms;
    bool manual_only; /**< A middle S2 frame inhibits requests until a healthy OFF. */
    bool direct_manual_control; /**< Opt-in: S1 & S2 ignored (both axes, always MANUAL when online). */
} DualRemoteConfig_s;

typedef struct
{
    DualRemoteConfig_s config;
    DbusDecoder_s decoder;
    uint8_t previous_axes;
    bool stop_pending;
    bool configured;
} DualRemote_s;

/** Candidate dual-axis source. S1 left: up=Yaw, middle=Pitch, down=both.
 * S2 right: up=MANUAL, down=OFF. Middle is unavailable on the camera firmware.
 * Offline fixtures can exercise the historical AUTO decoder behavior. */
bool DualRemoteInit(DualRemote_s *remote, const DualRemoteConfig_s *config);
void DualRemoteReceiveByte(DualRemote_s *remote, uint8_t byte, uint32_t received_ms);
/** Directly copies a decoded DBUS snapshot (for shared-remote merged builds). */
void DualRemoteApplyInput(DualRemote_s *remote, const DbusInput_s *input);
void DualRemoteInvalidate(DualRemote_s *remote);
/** Consumes pending stops once; polling never renews RX time. */
DualGimbalRequest_s DualRemoteTake(DualRemote_s *remote, uint32_t now_ms);
#endif

#ifndef VIRTUAL_GIMBAL_HARDWARE_H
#define VIRTUAL_GIMBAL_HARDWARE_H
#include "dual_runtime.h"
#include "imu_pipeline.h"
#include "fake_bmi088.h"

/* HYPOTHETICAL physics/transport values, not identified DM4310 parameters.
 * This entire directory is host-only and excluded from all firmware manifests. */
typedef struct
{
    double inertia[2], damping[2], coulomb[2], gravity_nm, torque_limit_nm, torque_time_constant_s;
    double gyro_noise_rad_s, accel_noise_m_s2;
    unsigned tx_delay_ms, feedback_delay_ms, vision_delay_ms, imu_delay_ms, remote_delay_ms, feedback_period_ms;
    unsigned drop_every_feedback, drop_every_vision;
    uint32_t seed;
} VirtualPlantConfig_s;
typedef struct
{
    double angle, rate, torque, commanded_torque, temperature;
    uint32_t last_command_ms;
    bool enabled;
} VirtualMotor_s;
typedef enum { VIRTUAL_TX, VIRTUAL_RX, VIRTUAL_VISION, VIRTUAL_REMOTE } VirtualEventKind_e;
typedef struct
{
    uint32_t due_ms, sequence;
    uint16_t id;
    uint8_t bytes[34], length, axis;
    VirtualEventKind_e kind;
    bool used;
} VirtualEvent_s;
typedef struct
{
    double angle[2], rate[2], base_yaw, base_rate;
} VirtualPose_s;
typedef struct
{
    DualRuntime_s runtime;
    ImuPipeline_s imu;
    FakeBmi088_s bmi;
    VirtualPlantConfig_s config;
    VirtualMotor_s motor[2];
    VirtualEvent_s events[512];
    VirtualPose_s history[256];
    uint32_t now_ms, random, event_sequence;
    uint32_t feedback_sent[2], feedback_dropped[2], tx_frames, enable_frames, disable_frames, torque_frames;
    uint32_t vision_sent, vision_dropped;
    double external_torque[2], base_yaw, base_rate;
    bool jam[2], tx_fail, feedback_loss[2], imu_freeze, inject_motor_error, inject_hot;
    bool malformed_mode, corrupt_vision;
    bool actuator_saturated[2];
    /* Optional task-adapter test sink: enqueue received events instead of
     * delivering directly to the portable runtime. Never used by firmware. */
    void (*receive)(void *context, const VirtualEvent_s *event);
    void *receive_context;
} VirtualHardware_s;

DualRuntimeConfig_s VirtualRuntimeConfig(void);
VirtualPlantConfig_s VirtualPlantConfig(void);
bool VirtualInit(VirtualHardware_s *hardware, const DualRuntimeConfig_s *runtime, const VirtualPlantConfig_s *plant);
bool VirtualSend(void *context, const DmMitFrame_s frames[2], uint8_t mask, bool emergency);
/** One millisecond of virtual time; no sleeps, network, serial or device access. */
void VirtualTick(VirtualHardware_s *hardware);
void VirtualControl(VirtualHardware_s *hardware, bool invalid_imu);
void VirtualRemote(VirtualHardware_s *hardware, uint8_t mode_wire, uint8_t axes_wire, float yaw_stick, float pitch_stick);
void VirtualVision(VirtualHardware_s *hardware, uint8_t sequence, double yaw, double pitch, double yaw_rate, bool target);
#endif

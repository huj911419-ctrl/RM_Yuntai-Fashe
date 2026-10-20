/** @file dm_mit.h
 * @brief Explicitly configured DM MIT torque codec; no hardware ownership. */
#ifndef DM_MIT_H
#define DM_MIT_H
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint16_t esc_id;
    uint16_t master_id;
    float pmax_rad;
    float vmax_rad_s;
    float tmax_nm;               /* Wire scaling read from this motor, not a torque budget. */
    float motor_torque_limit_nm;
    float joint_torque_limit_nm;
    float motor_rad_per_joint_rad; /* External transmission only; verify DM feedback shaft. */
    int8_t direction;
    uint32_t command_timeout_ms;
    bool protocol_confirmed;     /* Exact model/firmware, MIT mode and scaling confirmed. */
} DmMitConfig_s;

typedef struct
{
    uint16_t id;
    uint8_t length;
    uint8_t data[8];
} DmMitFrame_s;

typedef struct
{
    float raw_motor_position_rad; /* Wrapped protocol position, never automatic multi-turn. */
    float motor_velocity_rad_s;
    float motor_torque_nm;
    uint32_t received_ms;
    uint8_t state;
    uint8_t mos_temperature_c;
    uint8_t rotor_temperature_c;
    bool on;
} DmMitFeedback_s;

/** Pure checked codec, not an enable/handshake state machine. No CAN writes,
 * zeroing, fault clearing or flash operations. Bus ownership stays in the BSP.
 * All config is explicit; default/zero configuration is rejected. */
bool DmMitConfigValid(const DmMitConfig_s *config);
/** Encodes Kp=Kd=0, q=dq=0 and joint torque mapped to motor Nm. Fresh external
 * closed-loop permission is mandatory; false clears frame length (do NOT send).
 * Quantization is bounded toward zero except the unavoidable half-LSB around
 * zero. Zero torque does not mean disabled or mechanically supported. */
bool DmMitEncodeTorque(const DmMitConfig_s *config, float joint_torque_nm,
                        bool closed_loop_permitted, uint32_t command_ms, uint32_t now_ms,
                        DmMitFrame_s *frame);
/** Accepts a standard 8-byte feedback frame only at the configured MASTER_ID.
 * A true return is parsing success, not health: caller checks state, temperature,
 * timestamp and its independently confirmed mode before granting permission. */
bool DmMitDecode(const DmMitConfig_s *config, const DmMitFrame_s *frame,
                  uint32_t received_ms, DmMitFeedback_s *feedback);
#endif

/** @file friction_guard.h
 *  @brief Pure C11 multi-layer anti-burnout guard for 3 M3508 friction wheels. */
#ifndef FRICTION_GUARD_H
#define FRICTION_GUARD_H

#include "friction_control.h"
#include <stdbool.h>
#include <stdint.h>

#define FRICTION_GUARD_TEMP_HIST_LEN 5U

typedef enum
{
    FRICTION_GUARD_NONE        = 0U,
    FRICTION_GUARD_STALL       = 1U << 0, /* Locked rotor / extreme drag. */
    FRICTION_GUARD_OVERCURRENT = 1U << 1, /* Leaky I^2*t thermal overload. */
    FRICTION_GUARD_ASYM_LOAD   = 1U << 2, /* Single-wheel abnormal current vs peers. */
    FRICTION_GUARD_TEMP_DELTA  = 1U << 3, /* Single-wheel overheating vs peers. */
    FRICTION_GUARD_TEMP_RISE   = 1U << 4  /* Rapid 5 s temperature surge. */
} FrictionGuardFault_e;

typedef struct
{
    bool initialized;
    uint32_t last_ms;
    uint32_t stall_ms[FRICTION_MOTOR_COUNT];
    uint32_t asym_ms[FRICTION_MOTOR_COUNT];
    uint32_t temp_delta_ms[FRICTION_MOTOR_COUNT];
    float i2t[FRICTION_MOTOR_COUNT];
    uint32_t temp_sample_ms;
    uint8_t temp_hist[FRICTION_MOTOR_COUNT][FRICTION_GUARD_TEMP_HIST_LEN];
    uint8_t temp_hist_idx;
    uint8_t temp_hist_count;
} FrictionGuard_s;

void FrictionGuardInit(FrictionGuard_s *guard, uint32_t now_ms);

/** Evaluate all 5 burnout guards. Returns bitmask of active FrictionGuardFault_e
 *  (0 = healthy). When non-zero and fault_wheel_out != NULL, writes offending
 *  wheel index 1..3 (0 if none). */
uint32_t FrictionGuardStep(FrictionGuard_s *guard,
                           const Friction_Status_s *status,
                           const float output[FRICTION_MOTOR_COUNT],
                           uint32_t now_ms,
                           uint8_t *fault_wheel_out);

#endif

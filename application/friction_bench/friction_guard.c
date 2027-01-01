/** @file friction_guard.c
 *  @brief Pure C11 multi-layer anti-burnout guard for 3 M3508 friction wheels. */
#include "friction_guard.h"
#include <math.h>
#include <string.h>

#define GUARD_STALL_REF_MIN_RPM     300.0f
#define GUARD_STALL_ABS_RPM         150.0f
#define GUARD_STALL_LAG_RPM         1800.0f
#define GUARD_STALL_OUT_MIN         3500.0f
#define GUARD_STALL_IQ_MIN          3000.0f
#define GUARD_STALL_TRIP_MS         250U

#define GUARD_I2T_ACCUM_MIN         4000.0f
#define GUARD_I2T_DECAY_MAX         3500.0f
#define GUARD_I2T_SCALE             10000.0f
#define GUARD_I2T_DECAY_RATE        0.5f
#define GUARD_I2T_TRIP              0.35f

#define GUARD_ASYM_REF_MIN_RPM      400.0f
#define GUARD_ASYM_LAG_MAX_RPM      400.0f
#define GUARD_ASYM_SPREAD_MAX_RPM   300.0f
#define GUARD_ASYM_IQ_MIN           3000.0f
#define GUARD_ASYM_EXCESS_IQ        2500.0f
#define GUARD_ASYM_TRIP_MS          600U

#define GUARD_TEMP_DELTA_MIN_C      45U
#define GUARD_TEMP_DELTA_EXCESS_C   18U
#define GUARD_TEMP_DELTA_TRIP_MS    500U

#define GUARD_TEMP_RISE_PERIOD_MS   1000U
#define GUARD_TEMP_RISE_MIN_C       38U
#define GUARD_TEMP_RISE_EXCESS_C    12U

void FrictionGuardInit(FrictionGuard_s *guard, uint32_t now_ms)
{
    if (guard == NULL)
    {
        return;
    }
    memset(guard, 0, sizeof(*guard));
    guard->initialized = true;
    guard->last_ms = now_ms;
    guard->temp_sample_ms = now_ms;
}

uint32_t FrictionGuardStep(FrictionGuard_s *guard,
                           const Friction_Status_s *status,
                           const float output[FRICTION_MOTOR_COUNT],
                           uint32_t now_ms,
                           uint8_t *fault_wheel_out)
{
    if (fault_wheel_out != NULL)
    {
        *fault_wheel_out = 0U;
    }
    if (guard == NULL || status == NULL)
    {
        return FRICTION_GUARD_NONE;
    }
    if (!guard->initialized)
    {
        FrictionGuardInit(guard, now_ms);
    }

    uint32_t dt_ms = (uint32_t)(now_ms - guard->last_ms);
    guard->last_ms = now_ms;
    if (dt_ms > 100U)
    {
        dt_ms = 100U;
    }
    float dt_s = (float)dt_ms * 0.001f;

    uint32_t fault = FRICTION_GUARD_NONE;
    uint8_t fault_wheel = 0U;

    const bool all_enabled = (status->enabled_mask == FRICTION_ALL_MOTORS);
    const bool all_online = (status->online_mask == FRICTION_ALL_MOTORS);

    bool asym_window_ok = all_enabled && all_online;
    float rpm_min = 0.0f;
    float rpm_max = 0.0f;
    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        float rpm_i = status->feedback[i].rpm;
        float ref_i = status->reference_rpm[i];
        if (asym_window_ok)
        {
            if (!isfinite(rpm_i) || !isfinite(ref_i) ||
                ref_i < GUARD_ASYM_REF_MIN_RPM ||
                (ref_i - rpm_i) > GUARD_ASYM_LAG_MAX_RPM)
            {
                asym_window_ok = false;
            }
            if (i == 0U || rpm_i < rpm_min) rpm_min = rpm_i;
            if (i == 0U || rpm_i > rpm_max) rpm_max = rpm_i;
        }
    }
    if (asym_window_ok && (rpm_max - rpm_min) >= GUARD_ASYM_SPREAD_MAX_RPM)
    {
        asym_window_ok = false;
    }

    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        bool en = (status->enabled_mask & (1U << i)) != 0U;
        bool on = (status->online_mask & (1U << i)) != 0U;
        float ref = status->reference_rpm[i];
        float rpm = status->feedback[i].rpm;
        float iq_abs = fabsf((float)status->feedback[i].current_raw);
        float out_abs = (output != NULL && isfinite(output[i])) ? fabsf(output[i]) : 0.0f;
        float iq_eff = (out_abs > iq_abs) ? out_abs : iq_abs;
        uint8_t temp = status->feedback[i].temperature_c;

        /* 2. Leaky I^2*t thermal overload (decays smoothly even when disabled). */
        if (en && on && iq_eff > GUARD_I2T_ACCUM_MIN)
        {
            float ratio = iq_eff / GUARD_I2T_SCALE;
            guard->i2t[i] += ratio * ratio * dt_s;
        }
        else if (iq_eff < GUARD_I2T_DECAY_MAX || !en)
        {
            guard->i2t[i] -= GUARD_I2T_DECAY_RATE * dt_s;
            if (guard->i2t[i] < 0.0f)
            {
                guard->i2t[i] = 0.0f;
            }
        }
        if (en && guard->i2t[i] >= GUARD_I2T_TRIP)
        {
            fault |= FRICTION_GUARD_OVERCURRENT;
            if (fault_wheel == 0U) fault_wheel = (uint8_t)(i + 1U);
        }

        /* 1. Locked rotor / extreme drag stall. */
        bool stall_cond = en && on && isfinite(ref) && isfinite(rpm) &&
                          ref >= GUARD_STALL_REF_MIN_RPM &&
                          (fabsf(rpm) < GUARD_STALL_ABS_RPM || (ref - rpm) > GUARD_STALL_LAG_RPM) &&
                          (out_abs >= GUARD_STALL_OUT_MIN || iq_abs >= GUARD_STALL_IQ_MIN);
        if (stall_cond)
        {
            guard->stall_ms[i] += dt_ms;
            if (guard->stall_ms[i] >= GUARD_STALL_TRIP_MS)
            {
                fault |= FRICTION_GUARD_STALL;
                if (fault_wheel == 0U) fault_wheel = (uint8_t)(i + 1U);
            }
        }
        else
        {
            guard->stall_ms[i] = 0U;
        }

        /* 3. Abnormal single-wheel steady load vs peers (ignores mid-shot dips). */
        if (asym_window_ok)
        {
            float peer_sum = 0.0f;
            for (unsigned j = 0U; j < FRICTION_MOTOR_COUNT; ++j)
            {
                if (j != i)
                {
                    peer_sum += fabsf((float)status->feedback[j].current_raw);
                }
            }
            float peer_mean = peer_sum * 0.5f;
            if (iq_abs > GUARD_ASYM_IQ_MIN && (iq_abs - peer_mean) > GUARD_ASYM_EXCESS_IQ)
            {
                guard->asym_ms[i] += dt_ms;
                if (guard->asym_ms[i] >= GUARD_ASYM_TRIP_MS)
                {
                    fault |= FRICTION_GUARD_ASYM_LOAD;
                    if (fault_wheel == 0U) fault_wheel = (uint8_t)(i + 1U);
                }
            }
            else
            {
                guard->asym_ms[i] = 0U;
            }
        }
        else
        {
            guard->asym_ms[i] = 0U;
        }

        /* 4. Single-wheel overheating relative to coolest peer. */
        if (all_online)
        {
            uint8_t min_other = 255U;
            for (unsigned j = 0U; j < FRICTION_MOTOR_COUNT; ++j)
            {
                if (j != i && status->feedback[j].temperature_c < min_other)
                {
                    min_other = status->feedback[j].temperature_c;
                }
            }
            if (temp >= GUARD_TEMP_DELTA_MIN_C &&
                min_other <= temp &&
                (unsigned)(temp - min_other) >= GUARD_TEMP_DELTA_EXCESS_C)
            {
                guard->temp_delta_ms[i] += dt_ms;
                if (guard->temp_delta_ms[i] >= GUARD_TEMP_DELTA_TRIP_MS)
                {
                    fault |= FRICTION_GUARD_TEMP_DELTA;
                    if (fault_wheel == 0U) fault_wheel = (uint8_t)(i + 1U);
                }
            }
            else
            {
                guard->temp_delta_ms[i] = 0U;
            }
        }
        else
        {
            guard->temp_delta_ms[i] = 0U;
        }
    }

    /* 5. Rapid 5-second temperature surge detection. */
    if ((uint32_t)(now_ms - guard->temp_sample_ms) >= GUARD_TEMP_RISE_PERIOD_MS)
    {
        guard->temp_sample_ms = now_ms;
        uint8_t idx = guard->temp_hist_idx;
        for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
        {
            bool on = (status->online_mask & (1U << i)) != 0U;
            uint8_t temp = status->feedback[i].temperature_c;
            if (guard->temp_hist_count >= FRICTION_GUARD_TEMP_HIST_LEN && on)
            {
                uint8_t old_temp = guard->temp_hist[i][idx];
                if (temp >= GUARD_TEMP_RISE_MIN_C &&
                    temp >= old_temp &&
                    (unsigned)(temp - old_temp) >= GUARD_TEMP_RISE_EXCESS_C)
                {
                    fault |= FRICTION_GUARD_TEMP_RISE;
                    if (fault_wheel == 0U) fault_wheel = (uint8_t)(i + 1U);
                }
            }
            guard->temp_hist[i][idx] = on ? temp : 0U;
        }
        guard->temp_hist_idx = (uint8_t)((idx + 1U) % FRICTION_GUARD_TEMP_HIST_LEN);
        if (guard->temp_hist_count < FRICTION_GUARD_TEMP_HIST_LEN)
        {
            ++guard->temp_hist_count;
        }
    }

    if (fault_wheel_out != NULL)
    {
        *fault_wheel_out = fault_wheel;
    }
    return fault;
}

#include "shot_event_log.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum
{
    SHOT_CMD_OFF = 0U,
    SHOT_CMD_SINGLE = 1U,
    SHOT_FEEDER_READY = 1U,
    SHOT_FEEDER_ADVANCE = 2U,
    SHOT_FEEDER_REVERSE = 3U,
    SHOT_FEEDER_SETTLE = 4U,
    SHOT_FEEDER_FAULT = 5U
};

static void StoreRecord(ShotEventLog_s *log, const ShotEventRecord_s *rec)
{
    uint32_t idx = log->write_count % SHOT_EVENT_CAPACITY;
    log->records[idx] = *rec;
    ++log->write_count;
    if (log->write_count - log->emitted_count > SHOT_EVENT_CAPACITY)
    {
        log->emitted_count = log->write_count - SHOT_EVENT_CAPACITY;
    }
}

static void FinalizeCurrent(ShotEventLog_s *log, const ShotEventSample_s *sample, bool from_new_command)
{
    ShotEventActive_s *a = &log->current;
    if (!a->active)
    {
        return;
    }
    if (!a->rec.has_done)
    {
        a->rec.end_angle_rad = sample->disk_angle_rad;
    }
    if (!from_new_command || !a->rec.has_done)
    {
        a->rec.end_state = sample->feeder_state;
        a->rec.feeder_fault |= sample->feeder_fault;
        a->rec.friction_fault |= sample->friction_fault;
    }
    StoreRecord(log, &a->rec);
    memset(a, 0, sizeof(*a));
}

static void BeginSession(ShotEventLog_s *log, const ShotEventSample_s *sample)
{
    ShotEventActive_s *a = &log->current;
    memset(a, 0, sizeof(*a));
    a->active = true;
    ++log->next_shot_seq;
    a->rec.shot_seq = log->next_shot_seq;
    a->rec.tx_id = sample->tx_id;
    a->rec.cmd_ms = sample->command_ms;
    a->start_indexes = log->have_prev ? log->prev_indexes : sample->completed_indexes;
    a->rec.park_angle_rad = log->have_prev ? log->prev_angle_rad : sample->disk_angle_rad;
    a->rec.end_angle_rad = a->rec.park_angle_rad;
    a->rec.max_angle_rad = sample->disk_angle_rad > a->rec.park_angle_rad
                               ? sample->disk_angle_rad
                               : a->rec.park_angle_rad;
    a->prev_feeder_state = sample->feeder_state;
}

static bool EvaluateBiteSample(ShotEventLog_s *log, const ShotEventSample_s *sample,
                               uint32_t dt_ms, uint32_t *bite_event_ms,
                               float *step_drop_rpm, int32_t *step_iq_abs)
{
    uint8_t bite_wheels = 0U;
    float max_drop = 0.0f;
    int32_t max_iq = 0;

    for (unsigned i = 0U; i < SHOT_EVENT_WHEEL_COUNT; ++i)
    {
        bool active_wheel = ((sample->enabled_mask & (1U << i)) != 0U) &&
                            ((sample->online_mask & (1U << i)) != 0U);
        int32_t iq_abs = abs((int)sample->current_raw[i]);
        if (iq_abs > max_iq)
        {
            max_iq = iq_abs;
        }
        if (!active_wheel || sample->ref_rpm[i] < 1000.0f)
        {
            continue;
        }
        float drop = sample->ref_rpm[i] - sample->rpm[i];
        if (drop > max_drop)
        {
            max_drop = drop;
        }
        float thresh = fmaxf(250.0f, 0.08f * sample->ref_rpm[i]);
        if (drop >= thresh && iq_abs >= 4000)
        {
            ++bite_wheels;
        }
    }

    *step_drop_rpm = max_drop;
    *step_iq_abs = max_iq;

    if (bite_wheels == 0U)
    {
        log->bite_streak = 0U;
        if (!log->quiet_since_last_bite)
        {
            log->quiet_ms += dt_ms;
            if (log->quiet_ms >= SHOT_EVENT_BITE_QUIET_MS)
            {
                log->quiet_since_last_bite = true;
            }
        }
        return false;
    }

    if (bite_wheels == 1U)
    {
        log->bite_streak = 0U;
        if (!log->quiet_since_last_bite)
        {
            log->quiet_ms = 0U;
        }
        return false;
    }

    /* >= 2 wheels simultaneously loaded */
    if (log->bite_streak == 0U)
    {
        log->streak_start_ms = sample->now_ms;
    }
    if (!log->quiet_since_last_bite)
    {
        log->quiet_ms = 0U;
    }
    if (log->bite_streak < 255U)
    {
        ++log->bite_streak;
    }

    if (log->bite_streak >= SHOT_EVENT_BITE_DEBOUNCE_MS)
    {
        uint32_t event_ms = log->streak_start_ms;
        bool blank_ok = (!log->have_last_bite) ||
                        ((uint32_t)(event_ms - log->last_bite_ms) >= SHOT_EVENT_BITE_BLANK_MS);
        if (log->quiet_since_last_bite && blank_ok)
        {
            log->have_last_bite = true;
            log->last_bite_ms = event_ms;
            log->quiet_since_last_bite = false;
            log->quiet_ms = 0U;
            *bite_event_ms = event_ms;
            return true;
        }
    }
    return false;
}

void ShotEventLogInit(ShotEventLog_s *log)
{
    if (log == NULL)
    {
        return;
    }
    memset(log, 0, sizeof(*log));
    log->quiet_since_last_bite = true;
    log->quiet_ms = SHOT_EVENT_BITE_QUIET_MS;
}

void ShotEventLogResetHistory(ShotEventLog_s *log)
{
    if (log == NULL)
    {
        return;
    }
    log->write_count = 0U;
    log->emitted_count = 0U;
    log->unexpected_bites = 0U;
    log->last_unexpected_bite_ms = 0U;
    log->next_shot_seq = 0U;
    memset(log->records, 0, sizeof(log->records));
    memset(&log->current, 0, sizeof(log->current));
}

void ShotEventLogStep(ShotEventLog_s *log, const ShotEventSample_s *sample)
{
    if (log == NULL || sample == NULL)
    {
        return;
    }

    uint32_t dt_ms = 1U;
    if (log->have_prev)
    {
        uint32_t diff = sample->now_ms - log->prev_now_ms;
        dt_ms = (diff > 0U && diff <= 20U) ? diff : 1U;
    }

    bool new_single = sample->have_command &&
                      sample->command_mode == SHOT_CMD_SINGLE &&
                      sample->tx_id != 0U &&
                      (!log->have_single_tx_id || sample->tx_id != log->last_single_tx_id);

    if (new_single)
    {
        if (log->current.active)
        {
            FinalizeCurrent(log, sample, true);
        }
        log->last_single_tx_id = sample->tx_id;
        log->have_single_tx_id = true;
        BeginSession(log, sample);
    }

    uint32_t bite_event_ms = 0U;
    float step_drop = 0.0f;
    int32_t step_iq = 0;
    bool bite_confirmed = EvaluateBiteSample(log, sample, dt_ms, &bite_event_ms, &step_drop, &step_iq);

    ShotEventActive_s *a = &log->current;
    if (a->active)
    {
        if (sample->prestage_active)
        {
            a->prestage_seen = true;
        }
        float abs_rate = fabsf(sample->disk_rate_rad_s);
        if (!a->prestage_seen)
        {
            if (sample->disk_angle_rad > a->rec.max_angle_rad)
            {
                a->rec.max_angle_rad = sample->disk_angle_rad;
            }
            float abs_eff = fabsf(sample->effort);
            if (abs_eff > a->rec.eff_pk)
            {
                a->rec.eff_pk = abs_eff;
            }
            if (abs_rate > a->rec.rate_pk)
            {
                a->rec.rate_pk = abs_rate;
            }
        }
        if (step_drop > a->rec.max_drop_rpm)
        {
            a->rec.max_drop_rpm = step_drop;
        }
        if (step_iq > a->rec.iq_pk_max)
        {
            a->rec.iq_pk_max = step_iq;
        }
        a->rec.end_state = sample->feeder_state;
        a->rec.feeder_fault |= sample->feeder_fault;
        a->rec.friction_fault |= sample->friction_fault;

        if (!a->rec.has_start &&
            (sample->feeder_state == SHOT_FEEDER_ADVANCE || abs_rate >= 0.3f))
        {
            a->rec.has_start = true;
            a->rec.start_ms = sample->now_ms;
        }

        if (sample->feeder_state == SHOT_FEEDER_ADVANCE ||
            sample->feeder_state == SHOT_FEEDER_REVERSE ||
            sample->feeder_state == SHOT_FEEDER_SETTLE)
        {
            a->saw_motion = true;
        }

        if (sample->feeder_state == SHOT_FEEDER_REVERSE &&
            a->prev_feeder_state != SHOT_FEEDER_REVERSE &&
            a->rec.retries < 255U)
        {
            ++a->rec.retries;
        }
        a->prev_feeder_state = sample->feeder_state;

        if (bite_confirmed)
        {
            if (a->rec.bite_count < 255U)
            {
                ++a->rec.bite_count;
            }
            if (!a->rec.has_bite)
            {
                a->rec.has_bite = true;
                a->rec.bite_ms = bite_event_ms;
                a->rec.bite_angle_rad = sample->disk_angle_rad;
            }
            else if (!a->rec.has_bite2)
            {
                a->rec.has_bite2 = true;
                a->rec.bite2_ms = bite_event_ms;
            }
        }

        if (!a->rec.has_done &&
            (sample->completed_indexes > a->start_indexes ||
             (a->saw_motion && sample->feeder_state == SHOT_FEEDER_READY)))
        {
            a->rec.has_done = true;
            a->rec.done_ms = sample->now_ms;
            a->rec.end_angle_rad = sample->disk_angle_rad;
        }

        if (!a->fault_seen &&
            (sample->feeder_state == SHOT_FEEDER_FAULT ||
             sample->feeder_fault != 0U ||
             sample->friction_fault != 0U))
        {
            a->fault_seen = true;
            a->fault_ms = sample->now_ms;
        }

        bool should_close = false;
        if (sample->jog_active)
        {
            should_close = true;
        }
        else if (!a->rec.has_done && !a->rec.has_bite &&
                 sample->have_command && sample->command_mode == SHOT_CMD_OFF)
        {
            should_close = true;
        }
        else if (a->fault_seen && (uint32_t)(sample->now_ms - a->fault_ms) >= SHOT_EVENT_FAULT_TAIL_MS)
        {
            should_close = true;
        }
        else if (a->rec.has_done && (uint32_t)(sample->now_ms - a->rec.done_ms) >= SHOT_EVENT_POST_DONE_MS)
        {
            should_close = true;
        }
        else if (!a->rec.has_start && !a->saw_motion && !a->fault_seen &&
                 (uint32_t)(sample->now_ms - a->rec.cmd_ms) >= SHOT_EVENT_NO_START_MS)
        {
            should_close = true;
        }
        else if (!a->rec.has_done && !a->fault_seen &&
                 (uint32_t)(sample->now_ms - a->rec.cmd_ms) >= 5000U)
        {
            should_close = true;
        }

        if (should_close)
        {
            FinalizeCurrent(log, sample, false);
        }
    }
    else if (bite_confirmed)
    {
        ++log->unexpected_bites;
        log->last_unexpected_bite_ms = bite_event_ms;
    }

    log->have_prev = true;
    log->prev_now_ms = sample->now_ms;
    log->prev_indexes = sample->completed_indexes;
    log->prev_angle_rad = sample->disk_angle_rad;
}

uint32_t ShotEventLogPopUnread(ShotEventLog_s *log, ShotEventRecord_s *out, uint32_t max_out)
{
    if (log == NULL || out == NULL || max_out == 0U)
    {
        return 0U;
    }
    uint32_t avail = log->write_count - log->emitted_count;
    if (avail > SHOT_EVENT_CAPACITY)
    {
        log->emitted_count = log->write_count - SHOT_EVENT_CAPACITY;
        avail = SHOT_EVENT_CAPACITY;
    }
    uint32_t n = avail < max_out ? avail : max_out;
    for (uint32_t i = 0U; i < n; ++i)
    {
        uint32_t seq = log->emitted_count + i;
        out[i] = log->records[seq % SHOT_EVENT_CAPACITY];
    }
    log->emitted_count += n;
    return n;
}

void ShotEventLogSnapshot(const ShotEventLog_s *log, ShotEventRecord_s *out,
                          uint32_t max_out, ShotEventStats_s *stats_out)
{
    if (stats_out != NULL)
    {
        memset(stats_out, 0, sizeof(*stats_out));
    }
    if (log == NULL)
    {
        return;
    }
    uint32_t stored = log->write_count < SHOT_EVENT_CAPACITY ? log->write_count : SHOT_EVENT_CAPACITY;
    if (stats_out != NULL)
    {
        stats_out->total_count = log->write_count;
        stats_out->stored_count = stored;
        stats_out->unexpected_bites = log->unexpected_bites;
        stats_out->last_unexpected_bite_ms = log->last_unexpected_bite_ms;
    }
    if (out == NULL || max_out == 0U || stored == 0U)
    {
        return;
    }
    uint32_t start = log->write_count - stored;
    uint32_t n = stored < max_out ? stored : max_out;
    start += stored - n;
    for (uint32_t i = 0U; i < n; ++i)
    {
        out[i] = log->records[(start + i) % SHOT_EVENT_CAPACITY];
    }
}

bool ShotEventLogHasBiteSince(const ShotEventLog_s *log, uint32_t since_ms)
{
    return log != NULL && log->have_last_bite &&
           (uint32_t)(log->last_bite_ms - since_ms) < 0x80000000U;
}

double ShotEventModIndexRad(double angle_rad)
{
    if (!isfinite(angle_rad))
    {
        return 0.0;
    }
    double m = fmod(angle_rad, SHOT_EVENT_INDEX_RAD);
    if (m < 0.0)
    {
        m += SHOT_EVENT_INDEX_RAD;
    }
    return m;
}

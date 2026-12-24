/** @file shot_event_log.h
 *  @brief Read-only 1-kHz per-shot event tracker and wheel-bite detector.
 *
 *  Portable C11 module with zero HAL, RTOS, or bus dependencies.
 *  Observes existing motor/feeder telemetry only; never alters control outputs.
 */
#ifndef SHOT_EVENT_LOG_H
#define SHOT_EVENT_LOG_H

#include <stdbool.h>
#include <stdint.h>

#define SHOT_EVENT_CAPACITY 32U
#define SHOT_EVENT_WHEEL_COUNT 3U
#define SHOT_EVENT_INDEX_RAD 1.0471975511965976
#define SHOT_EVENT_BITE_DEBOUNCE_MS 3U
#define SHOT_EVENT_BITE_BLANK_MS 80U
#define SHOT_EVENT_BITE_QUIET_MS 10U
#define SHOT_EVENT_POST_DONE_MS 400U
#define SHOT_EVENT_FAULT_TAIL_MS 100U
#define SHOT_EVENT_NO_START_MS 300U

typedef struct
{
    uint32_t now_ms;
    float ref_rpm[SHOT_EVENT_WHEEL_COUNT];
    float rpm[SHOT_EVENT_WHEEL_COUNT];
    int16_t current_raw[SHOT_EVENT_WHEEL_COUNT];
    uint8_t enabled_mask;
    uint8_t online_mask;
    uint32_t friction_fault;

    uint32_t tx_id;
    uint8_t command_mode; /* 0=OFF, 1=SINGLE, 2=CONTINUOUS */
    bool have_command;
    uint32_t command_ms;
    uint8_t feeder_state; /* 0=DISABLED, 1=READY, 2=ADVANCE, 3=REVERSE, 4=SETTLE, 5=FAULT */
    uint32_t feeder_fault;
    uint32_t completed_indexes;
    float disk_angle_rad;
    float disk_rate_rad_s;
    float effort;
    bool jog_active;
    bool prestage_active;
} ShotEventSample_s;

typedef struct
{
    uint32_t shot_seq;
    uint32_t tx_id;
    uint32_t cmd_ms;
    uint32_t start_ms;
    uint32_t done_ms;
    uint32_t bite_ms;
    uint32_t bite2_ms;
    bool has_start;
    bool has_done;
    bool has_bite;
    bool has_bite2;
    uint8_t bite_count;
    float park_angle_rad;
    float bite_angle_rad;
    float end_angle_rad;
    float max_angle_rad;
    float eff_pk;
    float rate_pk;
    uint8_t retries;
    float max_drop_rpm;
    int32_t iq_pk_max;
    uint8_t end_state;
    uint32_t feeder_fault;
    uint32_t friction_fault;
} ShotEventRecord_s;

typedef struct
{
    bool active;
    uint32_t start_indexes;
    bool saw_motion;
    bool prestage_seen;
    bool fault_seen;
    uint32_t fault_ms;
    uint8_t prev_feeder_state;
    ShotEventRecord_s rec;
} ShotEventActive_s;

typedef struct
{
    ShotEventRecord_s records[SHOT_EVENT_CAPACITY];
    uint32_t write_count;
    uint32_t emitted_count;
    uint32_t unexpected_bites;
    uint32_t last_unexpected_bite_ms;

    uint32_t next_shot_seq;
    uint32_t last_single_tx_id;
    bool have_single_tx_id;

    bool have_prev;
    uint32_t prev_now_ms;
    uint32_t prev_indexes;
    float prev_angle_rad;

    uint8_t bite_streak;
    bool quiet_since_last_bite;
    uint32_t streak_start_ms;
    uint32_t quiet_ms;
    uint32_t last_bite_ms;
    bool have_last_bite;

    ShotEventActive_s current;
} ShotEventLog_s;

typedef struct
{
    uint32_t total_count;
    uint32_t stored_count;
    uint32_t unexpected_bites;
    uint32_t last_unexpected_bite_ms;
} ShotEventStats_s;

void ShotEventLogInit(ShotEventLog_s *log);
void ShotEventLogResetHistory(ShotEventLog_s *log);
void ShotEventLogStep(ShotEventLog_s *log, const ShotEventSample_s *sample);
uint32_t ShotEventLogPopUnread(ShotEventLog_s *log, ShotEventRecord_s *out, uint32_t max_out);
void ShotEventLogSnapshot(const ShotEventLog_s *log, ShotEventRecord_s *out,
                          uint32_t max_out, ShotEventStats_s *stats_out);
bool ShotEventLogHasBiteSince(const ShotEventLog_s *log, uint32_t since_ms);
double ShotEventModIndexRad(double angle_rad);

#endif

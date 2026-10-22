/** @file fire_permission.h @brief Offline, per-index permission arbiter; no actuator IO. */
#ifndef FIRE_PERMISSION_H
#define FIRE_PERMISSION_H
#include <stdbool.h>
#include <stdint.h>
enum { FIRE_CONFIG=1U, FIRE_OPERATOR=2U, FIRE_FRICTION=4U, FIRE_FEEDER=8U,
    FIRE_GIMBAL=16U, FIRE_VISION=32U, FIRE_REFEREE=64U, FIRE_NOT_READY=128U,
    FIRE_BUDGET=256U, FIRE_TRANSACTION=512U, FIRE_REARM=1024U };
typedef struct
{
    uint32_t operator_timeout_ms, source_timeout_ms, referee_timeout_ms;
    bool policy_confirmed, require_gimbal, require_vision, require_referee;
} FirePermissionConfig_s;
typedef struct
{
    uint32_t received_ms;
    bool valid, healthy, ready;
} FireCondition_s;
typedef struct
{
    uint32_t id, received_ms;
    bool valid, requested; /* false is explicit operator OFF, not implicit stale data */
} FireRequest_s;
typedef struct
{
    FireCondition_s friction, feeder, gimbal, vision, referee;
    /* Conservative allocated credits for ONE monotonically numbered budget.
     * Immutable within budget_id. These are NOT raw heat units. The future
     * referee adapter must account for pending reservations before issuing a
     * new budget. There is deliberately no built-in competition rule value. */
    uint32_t budget_id, budget_indexes;
} FireInputs_s;
typedef struct
{
    uint32_t reasons, budget_remaining;
    bool permitted, new_grant, needs_off;
} FirePermissionStatus_s;
typedef struct
{
    FirePermissionConfig_s config;
    FirePermissionStatus_s status;
    uint32_t last_request_id, budget_id, budget_indexes, budget_spent;
    bool configured, have_request, last_requested, granted, have_budget;
} FirePermission_s;
bool FirePermissionInit(FirePermission_s *state, const FirePermissionConfig_s *config);
/** One grant reserves ONE index, repeats only renew its permission lease.
 * Feeder must receive SINGLE and this same transaction ID; never translate one
 * lease into CONTINUOUS. New active ID while feeder is busy is denied/latches.
 * Source recovery alone cannot rearm; fresh new explicit OFF is required.
 * No fault clearing, motor commands, CAN ownership or referee IO occurs here. */
void FirePermissionStep(FirePermission_s *state, const FireRequest_s *request,
                        const FireInputs_s *inputs, uint32_t now_ms);
#endif

/** @file fire_budget.h @brief Offline conservative index-credit ledger, no referee wire protocol. */
#ifndef FIRE_BUDGET_H
#define FIRE_BUDGET_H
#include <stdbool.h>
#include <stdint.h>
enum { BUDGET_CONFIG=1U, BUDGET_SOURCE=2U, BUDGET_SEQUENCE=4U, BUDGET_ACCOUNTING=8U,
       BUDGET_EMPTY=16U, BUDGET_REARM=32U, BUDGET_TIME=64U };
typedef enum { BUDGET_DENIED, BUDGET_RESERVED, BUDGET_DUPLICATE } FireBudgetResult_e;
typedef struct
{
    uint32_t source_epoch, timeout_ms, max_indexes;
    bool policy_confirmed;
} FireBudgetConfig_s;
typedef struct
{
    uint32_t epoch, sequence, received_ms, available_indexes;
    /* Cumulative reservations CERTIFIED included by the upstream conservative
     * availability calculation. NOT an optical count or simply a newer packet.
     * Zero is conservative until the external causal accounting is implemented. */
    uint64_t accounted_reservations;
    bool valid, healthy;
} FireBudgetSnapshot_s;
typedef struct
{
    uint32_t faults, budget_id, budget_indexes, remaining;
    uint64_t reserved, outstanding;
    bool healthy, needs_off;
} FireBudgetStatus_s;
typedef struct
{
    FireBudgetConfig_s config;
    FireBudgetSnapshot_s source;
    FireBudgetStatus_s status;
    uint32_t last_request_id, last_ms;
    bool configured, have_source, have_request, have_time, last_reserved, source_available;
} FireBudget_s;
/** Init only for an explicitly reconciled, stopped accounting session. Never
 * reinitialize on reconnect, OFF, timeout or budget exhaustion: it loses debt.
 * No competition constants, heat model, motor outputs or persistent storage. */
bool FireBudgetInit(FireBudget_s *ledger,const FireBudgetConfig_s *config);
/** Duplicates cannot renew freshness or alter capacity. New snapshots publish
 * an immutable (budget_id,budget_indexes) envelope for FirePermission, already
 * subtracting all reservations not certified accounted by the source. */
void FireBudgetUpdate(FireBudget_s *ledger,const FireBudgetSnapshot_s *source,uint32_t now_ms);
/** Only a verified fresh explicit operator OFF, with upstream sources healthy.
 * Consumes a new ID even if it fails. Does not refund or reset any reservation. */
bool FireBudgetOff(FireBudget_s *ledger,uint32_t request_id,uint32_t now_ms);
/** Call once for FirePermission.new_grant BEFORE dispatching SINGLE to feeder.
 * Only RESERVED is a new reservation. DUPLICATE is NOT a second permission.
 * A failed dispatch/unknown outcome still consumes its credit, no refund API. */
FireBudgetResult_e FireBudgetReserve(FireBudget_s *ledger,uint32_t request_id,uint32_t now_ms);
#endif

/** @file parameter_link.h
 * @brief Bounded RAM-only whole-profile transactions, one diagnostic owner. */
#ifndef PARAMETER_LINK_H
#define PARAMETER_LINK_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define PARAMETER_LINK_FIELDS 13U
#define PARAMETER_LINK_LEASE_MS 30000U
typedef struct
{
    const char *profile;
    unsigned count;
    void *context;
    bool (*read)(void *, float *, uint32_t *, bool *);
    const char *(*admit)(void *, uint32_t);
    const char *(*queue)(void *, const float *, uint32_t, uint32_t, uint32_t);
} ParameterLinkPort_s;
typedef struct
{
    ParameterLinkPort_s port;
    float staged[PARAMETER_LINK_FIELDS];
    uint32_t token, base_revision, expected_crc, started_ms, session;
    uint16_t received;
    const char *state;
} ParameterLink_s;
typedef bool (*ParameterLinkEmit_f)(void *, const char *);
void ParameterLinkInit(ParameterLink_s *, const ParameterLinkPort_s *);
uint32_t ParameterLinkChecksum(const float *, unsigned);
/** Does not perform IO. Session changes invalidate staging, never undo a commit.
 * Read freezes a local copy, emits END only after every line was accepted.
 * No request renews the fixed lease. QUEUED is never treated as APPLIED. */
bool ParameterLinkCommand(ParameterLink_s *, const char *, uint32_t, uint32_t, ParameterLinkEmit_f, void *);
#endif

/** Read-only page protocol. One sample copied under lock; never copy the ring. */
#include "record_diagnostics.h"
#include "gimbal.h"
#include <math.h>
#include <string.h>

static bool ParseSequence(const char *p, uint32_t *out)
{
    uint32_t n = 0U;
    if (*p == '\0') return false;
    for (; *p; ++p)
    {
        if (*p < '0' || *p > '9' || n > (UINT32_MAX - (unsigned)(*p - '0')) / 10U) return false;
        n = n * 10U + (unsigned)(*p - '0');
    }
    *out = n;
    return n != 0U;
}
static long Micro(float x) { return (long)TextConsoleScaled(x, 1000000.0); }
bool RecordDiagnosticsCommand(TextConsole_s *out, const char *line)
{
    bool info_only = strcmp(line, "record") == 0;
    uint32_t first = 0U;
    if (!info_only && (strncmp(line, "record ", 7) != 0 || !ParseSequence(line + 7, &first))) return false;
    if (TextConsolePending(out) != 0U)
    {
        TextConsolePrint(out, "[BUSY] previous output draining; retry record");
        return true;
    }
    ControlRecordInfo_s info;
    GimbalRecordInfo(&info);
    uint32_t dropped = out->dropped_lines;
    TextConsolePrint(out, "[record] schema=1 first=%lu next=%lu overwritten=%lu frozen=%u trigger=%lu fault=%lu period_ms=%u post=%u armed=%u",
        (unsigned long)info.first, (unsigned long)info.next, (unsigned long)info.overwritten, info.frozen,
        (unsigned long)info.trigger_sequence, (unsigned long)info.trigger_fault, CONTROL_RECORD_PERIOD_MS, info.post_remaining, info.trigger_ready);
    if (!info_only)
    {
        for (unsigned n = 0U; n < 4U && first <= UINT32_MAX - n; ++n)
        {
            uint32_t seq = first + n;
            if (seq >= info.next) break;
            ControlRecordSample_s s;
            if (!GimbalRecordRead(seq, &s))
            {
                TextConsolePrint(out, "[record_missing] seq=%lu", (unsigned long)seq);
                continue;
            }
            bool exportable = true;
            for (unsigned i = 0U; i < 2U; ++i)
            {
                const ControlRecordAxis_s *a = &s.axis[i];
                exportable = exportable && fabsf(a->target_rad) < 2147.0f && fabsf(a->measured_rad) < 2147.0f &&
                    fabsf(a->reference_rate_rad_s) < 2147.0f && fabsf(a->measured_rate_rad_s) < 2147.0f &&
                    fabsf(a->torque_nm) < 2147.0f && fabsf(a->integral_nm) < 2147.0f;
            }
            TextConsolePrint(out, "[rec] seq=%lu t=%lu ref=%lu fault=%lu flags=%lu mode=%u enabled=%u running=%u",
                (unsigned long)s.sequence, (unsigned long)s.time_ms, (unsigned long)s.reference_id,
                (unsigned long)s.fault, (unsigned long)(s.flags | (exportable ? 4U : 0U)), s.mode, s.enabled_mask, s.running_mask);
            for (unsigned i = 0U; i < 2U; ++i)
            {
                const ControlRecordAxis_s *a = &s.axis[i];
                TextConsolePrint(out, "[rec_axis] seq=%lu axis=%u target=%ld measured=%ld rate_ref=%ld rate=%ld torque=%ld integral=%ld sat=%u",
                    (unsigned long)s.sequence, i, Micro(a->target_rad), Micro(a->measured_rad),
                    Micro(a->reference_rate_rad_s), Micro(a->measured_rate_rad_s), Micro(a->torque_nm), Micro(a->integral_nm), a->saturated);
            }
        }
    }
    TextConsolePrint(out, "[record_end] start=%lu complete=%u", (unsigned long)first, dropped == out->dropped_lines);
    return true;
}

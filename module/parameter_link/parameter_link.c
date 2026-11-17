#include "parameter_link.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <float.h>
_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24, "IEEE binary32 required");
static uint32_t Bits(float x)
{
    uint32_t u;
    memcpy(&u, &x, 4);
    return u;
}
uint32_t ParameterLinkChecksum(const float *v, unsigned count)
{
    uint32_t crc = UINT32_MAX;
    for (unsigned i = 0; i < count; ++i)
    {
        uint32_t bits = Bits(v[i]);
        for (unsigned b = 0; b < 4; ++b)
        {
            crc ^= (bits >> (8U * b)) & 255U;
            for (unsigned j = 0; j < 8; ++j)
                crc = (crc >> 1) ^ (0xedb88320U & (0U - (crc & 1U)));
        }
    }
    return ~crc;
}
void ParameterLinkInit(ParameterLink_s *s, const ParameterLinkPort_s *p)
{
    memset(s, 0, sizeof(*s));
    s->port = *p;
    s->state = "IDLE";
}
static bool State(const ParameterLink_s *s, const char *state)
{
    return strcmp(s->state, state) == 0;
}
static bool Print(ParameterLinkEmit_f emit, void *context, const char *fmt, ...)
{
    char line[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    return n >= 0 && (size_t)n < sizeof(line) && emit(context, line);
}
static bool Number(const char *s, unsigned base, uint32_t *out)
{
    uint32_t n = 0;
    size_t length = strlen(s);
    if (!length || (base == 16 && length != 8))
        return false;
    for (size_t i = 0; i < length; ++i)
    {
        unsigned c = (unsigned char)s[i];
        unsigned d = c >= '0' && c <= '9'   ? c - '0'
                     : c >= 'a' && c <= 'f' ? c - 'a' + 10U
                     : c >= 'A' && c <= 'F' ? c - 'A' + 10U
                                            : 99U;
        if (d >= base || n > (UINT32_MAX - d) / base)
            return false;
        n = n * base + d;
    }
    *out = n;
    return true;
}
bool ParameterLinkCommand(ParameterLink_s *s, const char *line, uint32_t now, uint32_t session,
                          ParameterLinkEmit_f emit, void *context)
{
    if (strncmp(line, "param", 5) || (line[5] && line[5] != ' '))
        return false;
    const char *error = NULL;
    float current[PARAMETER_LINK_FIELDS] = {0};
    uint32_t revision = 0;
    bool pending = false;
    if (!s->state || !s->port.count || s->port.count > PARAMETER_LINK_FIELDS || !s->port.read)
        error = "UNAVAILABLE";
    if (error)
    {
        Print(emit, context, "PARAM ERROR code=%s", error);
        return true;
    }
    bool available = s->port.read(s->port.context, current, &revision, &pending);
    if (s->session != session && State(s, "STAGING"))
        s->state = "ABORTED";
    s->session = session;
    if (State(s, "STAGING") && now - s->started_ms >= PARAMETER_LINK_LEASE_MS)
        s->state = "EXPIRED";
    if (State(s, "QUEUED"))
    {
        if (available && revision != s->base_revision)
            s->state = (revision == s->base_revision + 1U &&
                        ParameterLinkChecksum(current, s->port.count) == s->expected_crc)
                           ? "APPLIED"
                           : "FAILED";
        else if (!pending)
            s->state = "FAILED";
    }
    char copy[80];
    const char *a[6];
    unsigned argc = 0;
    size_t length = strlen(line);
    if (length >= sizeof(copy))
        error = "SYNTAX";
    else
    {
        memcpy(copy, line, length + 1U);
        char *p = copy;
        while (*p && argc < 6)
        {
            a[argc++] = p;
            while (*p && *p != ' ')
                ++p;
            if (*p)
            {
                *p++ = 0;
                if (!*p || *p == ' ')
                {
                    error = "SYNTAX";
                    break;
                }
            }
        }
        if (*p || argc < 2)
            error = "SYNTAX";
    }
    if (error)
    {
        Print(emit, context, "PARAM ERROR code=%s", error);
        return true;
    }
    if (!strcmp(a[1], "info") && argc == 2)
    {
        Print(emit, context, "PARAM INFO schema=1 profile=%s count=%u revision=%lu storage=RAM writable=%u",
              s->port.profile, s->port.count, (unsigned long)revision, available ? 1U : 0U);
        return true;
    }
    if (!strcmp(a[1], "read") && argc == 2)
    {
        if (!available)
            error = "UNAVAILABLE";
        else
        {
            uint32_t crc = ParameterLinkChecksum(current, s->port.count);
            bool ok = Print(emit, context, "PARAM SNAP revision=%lu count=%u crc=%08lx",
                            (unsigned long)revision, s->port.count, (unsigned long)crc);
            for (unsigned i = 0; ok && i < s->port.count; ++i)
                ok = Print(emit, context, "PARAM VALUE index=%u bits=%08lx", i,
                           (unsigned long)Bits(current[i]));
            if (ok)
                Print(emit, context, "PARAM END revision=%lu crc=%08lx", (unsigned long)revision,
                      (unsigned long)crc);
            return true;
        }
    }
    else if (!strcmp(a[1], "begin") && argc == 5)
    {
        uint32_t token, base, crc;
        if (!Number(a[2], 10, &token) || !token || !Number(a[3], 10, &base) || !Number(a[4], 16, &crc))
            error = "SYNTAX";
        else if (State(s, "STAGING") || State(s, "QUEUED"))
            error = "BUSY";
        else if (token == s->token)
            error = "TOKEN";
        else if (!available)
            error = "UNAVAILABLE";
        else if (base != revision || revision == UINT32_MAX)
            error = "REVISION";
        else if ((error = s->port.admit(s->port.context, now)) == NULL)
        {
            s->token = token;
            s->base_revision = base;
            s->expected_crc = crc;
            s->received = 0;
            s->started_ms = now;
            s->state = "STAGING";
            Print(emit, context, "PARAM BEGIN token=%lu result=STAGING", (unsigned long)token);
            return true;
        }
    }
    else if ((!strcmp(a[1], "field") && argc == 5) ||
             ((!strcmp(a[1], "commit") || !strcmp(a[1], "abort") || !strcmp(a[1], "state")) && argc == 3))
    {
        uint32_t token;
        if (!Number(a[2], 10, &token) || !token)
            error = "SYNTAX";
        else if (token != s->token)
            error = "TOKEN";
        else if (!strcmp(a[1], "state"))
        {
            Print(emit, context, "PARAM STATE token=%lu result=%s revision=%lu", (unsigned long)token,
                  s->state, (unsigned long)revision);
            return true;
        }
        else if (State(s, "EXPIRED"))
            error = "EXPIRED";
        else if (!State(s, "STAGING"))
            error = "BUSY";
        else if (!strcmp(a[1], "abort"))
        {
            s->state = "ABORTED";
            Print(emit, context, "PARAM ABORT token=%lu result=ABORTED", (unsigned long)token);
            return true;
        }
        else if (!strcmp(a[1], "field"))
        {
            uint32_t index, bits;
            float value;
            if (!Number(a[3], 10, &index) || !Number(a[4], 16, &bits))
                error = "SYNTAX";
            else
            {
                memcpy(&value, &bits, 4);
                if (index >= s->port.count || !isfinite(value))
                    error = "RANGE";
                else
                {
                    s->staged[index] = value;
                    s->received |= (uint16_t)(1U << index);
                    Print(emit, context, "PARAM FIELD token=%lu index=%lu result=OK", (unsigned long)token,
                          (unsigned long)index);
                    return true;
                }
            }
        }
        else if (s->received != (1U << s->port.count) - 1U)
            error = "INCOMPLETE";
        else if (ParameterLinkChecksum(s->staged, s->port.count) != s->expected_crc)
            error = "CRC";
        else if (revision != s->base_revision)
            error = "REVISION";
        else if ((error = s->port.admit(s->port.context, now)) == NULL &&
                 (error = s->port.queue(s->port.context, s->staged, token, s->base_revision, now)) == NULL)
        {
            s->state = "QUEUED";
            Print(emit, context, "PARAM COMMIT token=%lu result=QUEUED", (unsigned long)token);
            return true;
        }
    }
    else
        error = "SYNTAX";
    Print(emit, context, "PARAM ERROR code=%s", error ? error : "UNAVAILABLE");
    return true;
}

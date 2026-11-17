#include "parameter_link.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static float value[2] = {1.0f, 2.0f}, staged[2];
static bool pending, running;
static uint32_t revision;
static char output[2048];
static size_t used;
static unsigned emit_limit = 99;
static bool Read(void *c, float *v, uint32_t *r, bool *p)
{
    (void)c;
    memcpy(v, value, sizeof(value));
    *r = revision;
    *p = pending;
    return true;
}
static const char *Admit(void *c, uint32_t now)
{
    (void)c;
    (void)now;
    return running || pending ? "BUSY" : NULL;
}
static const char *Queue(void *c, const float *v, uint32_t token, uint32_t base, uint32_t now)
{
    (void)c;
    (void)token;
    (void)now;
    assert(base == revision);
    memcpy(staged, v, sizeof(staged));
    pending = true;
    return NULL;
}
static bool Emit(void *c, const char *s)
{
    (void)c;
    if (!emit_limit--)
        return false;
    used += (size_t)snprintf(output + used, sizeof(output) - used, "%s\n", s);
    return true;
}
static void Command(ParameterLink_s *s, const char *line, uint32_t now, uint32_t session,
                    const char *expected)
{
    used = 0;
    output[0] = 0;
    emit_limit = 99;
    assert(ParameterLinkCommand(s, line, now, session, Emit, NULL));
    assert(strstr(output, expected));
}
int main(void)
{
    const ParameterLinkPort_s p = {
        .profile = "fixture", .count = 2, .read = Read, .admit = Admit, .queue = Queue};
    ParameterLink_s s;
    ParameterLinkInit(&s, &p);
    assert(ParameterLinkChecksum(value, 2) == 0x2e3fa576U);
    Command(&s, "param info", 0, 1, "count=2 revision=0");
    Command(&s, "param read", 0, 1, "bits=3f800000");
    used = 0;
    output[0] = 0;
    emit_limit = 2;
    ParameterLinkCommand(&s, "param read", 0, 1, Emit, NULL);
    assert(!strstr(output, "PARAM END"));
    Command(&s, "param begin 4294967296 0 2e3fa576", 0, 1, "SYNTAX");
    Command(&s, "param begin 1 0 2e3fa576", 0, 1, "STAGING");
    Command(&s, "param field 2 0 3f800000", 0, 1, "TOKEN");
    Command(&s, "param commit 1", 0, 1, "INCOMPLETE");
    Command(&s, "param field 1 0 7fc00000", 0, 1, "RANGE");
    Command(&s, "param field 1 0 3f800000", 0, 1, "OK");
    Command(&s, "param field 1 1 40000000", 0, 1, "OK");
    running = true;
    Command(&s, "param commit 1", 0, 1, "BUSY");
    running = false;
    Command(&s, "param commit 1", 0, 1, "QUEUED");
    assert(value[0] == 1 && revision == 0);
    Command(&s, "param abort 1", 0, 1, "BUSY");
    Command(&s, "param begin 2 0 2e3fa576", 0, 1, "BUSY");
    Command(&s, "param state 1", 0, 2, "QUEUED");
    memcpy(value, staged, sizeof(value));
    ++revision;
    pending = false;
    Command(&s, "param state 1", 0, 2, "APPLIED revision=1");
    Command(&s, "param begin 1 1 2e3fa576", 0, 2, "TOKEN");
    Command(&s, "param begin 2 0 2e3fa576", 0, 2, "REVISION");
    Command(&s, "param begin 2 1 2e3fa576", 0, 2, "STAGING");
    Command(&s, "param field 2 0 3f800000", 30000, 2, "EXPIRED");
    Command(&s, "param begin 3 1 2e3fa576", 30001, 2, "STAGING");
    Command(&s, "param state 3", 30002, 3, "ABORTED");
    Command(&s,"param begin 4 1 00000000",30003,3,"STAGING");
    Command(&s,"param field 4 0 3f800000",30003,3,"OK");
    Command(&s,"param field 4 1 40000000",30003,3,"OK");
    Command(&s,"param commit 4",30003,3,"CRC");
    Command(&s,"param field 4 0 3f800000 extra",30003,3,"SYNTAX");
    Command(&s,"param abort 4",30003,3,"ABORTED");
    puts("PASS exact binary32 snapshots, bounded transactions, no replay and owner application");
    return 0;
}

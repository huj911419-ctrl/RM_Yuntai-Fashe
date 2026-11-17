/* Production parser with an explicitly fake RAM backend; never any device IO. */
#include "parameter_link.h"
#include <stdio.h>
#include <string.h>
static float values[13] = {300, 1, 2, 0, 1500, 1, 2, 0, 1500, 1, 2, 0, 1500}, staged[13];
static uint32_t revision, now, session = 1;
static bool pending, running, hold;
static bool Read(void *c, float *v, uint32_t *r, bool *p)
{
    (void)c;
    memcpy(v, values, sizeof(values));
    *r = revision;
    *p = pending;
    return true;
}
static const char *Admit(void *c, uint32_t time)
{
    (void)c;
    (void)time;
    return running || pending ? "BUSY" : NULL;
}
static const char *Queue(void *c, const float *v, uint32_t token, uint32_t base, uint32_t time)
{
    (void)c;
    (void)token;
    (void)time;
    if (base != revision)
        return "REVISION";
    memcpy(staged, v, sizeof(staged));
    pending = true;
    return NULL;
}
static bool Emit(void *c, const char *s)
{
    (void)c;
    puts(s);
    return true;
}
int main(void)
{
    ParameterLink_s link;
    const ParameterLinkPort_s port = {
        .profile = "friction", .count = 13, .read = Read, .admit = Admit, .queue = Queue};
    ParameterLinkInit(&link, &port);
    char line[256];
    while (fgets(line, sizeof(line), stdin))
    {
        line[strcspn(line, "\r\n")] = 0;
        ++now;
        if (!strcmp(line, "!hold"))
        {
            hold = true;
            continue;
        }
        if (!strcmp(line, "!run"))
        {
            running = true;
            continue;
        }
        if (!strcmp(line, "!stop"))
        {
            running = false;
            continue;
        }
        if (!strcmp(line, "!expire"))
        {
            now += 30000;
            continue;
        }
        if (!strcmp(line, "!session"))
        {
            ++session;
            continue;
        }
        if (!strcmp(line, "!apply"))
        {
            hold = false;
            continue;
        }
        if (pending && !hold)
        {
            memcpy(values, staged, sizeof(values));
            ++revision;
            pending = false;
        }
        ParameterLinkCommand(&link, line, now, session, Emit, NULL);
        fflush(stdout);
    }
    return 0;
}

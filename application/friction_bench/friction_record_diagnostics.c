#include "friction_record_diagnostics.h"
#include "friction_record.h"
#include "friction_control.h"
#include "friction_config.h"
#include <math.h>
#include <string.h>
static bool Sequence(const char *text, uint32_t *out)
{
    uint32_t n=0U;
    if (*text=='\0') return false;
    for (;*text;++text)
    {
        if (*text<'0' || *text>'9' || n>(UINT32_MAX-(unsigned)(*text-'0'))/10U) return false;
        n=n*10U+(unsigned)(*text-'0');
    }
    *out=n; return n!=0U;
}
static long Rpm(float value) { return (long)TextConsoleScaled(round((double)value*1000.0),1.0); }
static long Raw(float value) { return (long)TextConsoleScaled(round((double)value),1.0); }
bool FrictionRecordCommand(TextConsole_s *out, const char *line)
{
    bool info_only=strcmp(line,"scope")==0, freeze=strcmp(line,"scope freeze")==0;
    uint32_t start=0U;
    if (!info_only && !freeze && (strncmp(line,"scope ",6)!=0 || !Sequence(line+6,&start))) return false;
    if (TextConsolePending(out)!=0U)
    { TextConsolePrint(out,"[BUSY] previous output draining; retry scope"); return true; }
    uint32_t dropped=out->dropped_lines;
    if (freeze)
        TextConsolePrint(out,"[scope_freeze] accepted=%u diagnostic_only=1",FrictionRecordRequestFreeze());
    FrictionRecordInfo_s info; FrictionRecordInfo(&info);
    static const Friction_Control_Config_s config=FRICTION_CONTROL_CONFIG;
    TextConsolePrint(out,"[scope] schema=2 available=%u first=%lu next=%lu frozen=%u manual=%u pending=%u trigger=%lu fault=%lu post=%u armed=%u",
        info.available,(unsigned long)info.first,(unsigned long)info.next,info.frozen,info.manual,info.pending,
        (unsigned long)info.trigger_sequence,(unsigned long)info.trigger_fault,info.post_remaining,info.armed);
    TextConsolePrint(out,"[scope_units] rpm_scale=1000 raw_scale=1 period_ms=1 capacity=%u feedback_timeout_ms=%lu command_timeout_ms=%lu max_step_ms=%lu",
        FRICTION_RECORD_CAPACITY,(unsigned long)config.feedback_timeout_ms,(unsigned long)config.command_timeout_ms,(unsigned long)config.max_step_ms);
    if (!info_only && !freeze)
    {
        for (unsigned n=0U;n<2U && start<=UINT32_MAX-n;++n)
        {
            uint32_t seq=start+n;
            if (seq>=info.next) break;
            FrictionRecordSample_s s;
            if (!FrictionRecordRead(seq,&s))
            { TextConsolePrint(out,"[scope_missing] seq=%lu",(unsigned long)seq); continue; }
            TextConsolePrint(out,"[fscope] seq=%lu t=%lu sample=%lu revision=%lu gen=%lu age=%lu step=%lu fault=%lu active=%lu",
                (unsigned long)s.sequence,(unsigned long)s.time_ms,(unsigned long)s.sample_id,(unsigned long)s.revision,
                (unsigned long)s.command_generation,(unsigned long)s.command_age_ms,(unsigned long)s.step_ms,
                (unsigned long)s.fault,(unsigned long)s.active_fault);
            TextConsolePrint(out,"[fscope_state] seq=%lu request=%u enabled=%u online=%u ready=%u phase=%u source=%u epoch=%lu rearm=%u",
                (unsigned long)s.sequence,s.requested,s.enabled,s.online,s.ready,s.phase,s.source,(unsigned long)s.source_epoch,s.rearm);
            for (unsigned i=0U;i<3U;++i)
            {
                const FrictionRecordWheel_s *w=&s.wheel[i];
                bool exportable=fabsf(w->target_rpm)<2000000.f && fabsf(w->reference_rpm)<2000000.f &&
                    fabsf(w->measured_rpm)<2000000.f && fabsf(w->output_raw)<2000000000.f &&
                    fabsf(w->p_raw)<2000000000.f && fabsf(w->i_raw)<2000000000.f && fabsf(w->d_raw)<2000000000.f;
                TextConsolePrint(out,"[fscope_w] seq=%lu wheel=%u rx=%lu target=%ld ref=%ld rpm=%ld out=%ld p=%ld i=%ld d=%ld iq=%d temp=%u flags=%u",
                    (unsigned long)s.sequence,i+1U,(unsigned long)w->feedback_ms,Rpm(w->target_rpm),Rpm(w->reference_rpm),Rpm(w->measured_rpm),
                    Raw(w->output_raw),Raw(w->p_raw),Raw(w->i_raw),Raw(w->d_raw),w->current_raw,w->temperature_c,
                    w->flags|(exportable?16U:0U));
                TextConsolePrint(out,"[fscope_rx] seq=%lu wheel=%u count=%lu reject=%lu ecd=%u rpm_raw=%d iq_raw=%d dir=%d",
                    (unsigned long)s.sequence,i+1U,(unsigned long)w->rx_count,(unsigned long)w->rejected_count,
                    w->encoder,w->raw_rpm,w->raw_current,w->direction);
            }
        }
    }
    TextConsolePrint(out,"[scope_end] start=%lu complete=%u",(unsigned long)start,dropped==out->dropped_lines);
    return true;
}

#include "friction.h"
#include "../../application/bench_features.h"
#include "friction_usb_command.h"
#include "friction_parameters.h"
#include "parameter_link.h"
#include "control_platform.h"
#include "runtime_events.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t clock_ms;
static bool fresh_feedback = true;
static DjiSpeedFeedback_s feedback[3];
static bool enabled[3];
static DjiSpeedTuning_s applied[3];
uint32_t ControlPlatformNowMs(void) { return clock_ms; }
uint32_t ControlPlatformEnter(void) { return 0U; }
void ControlPlatformExit(uint32_t value) { (void)value; }
bool DjiSpeedGroupInit(DjiSpeedGroup_s *group, const DjiSpeedMotorConfig_s *config, unsigned count)
{
    memset(group, 0, sizeof(*group));
    assert(count == 3U);
    memcpy(group->config, config, count * sizeof(*config));
    group->count = count;
    return group->initialized = true;
}
void DjiSpeedGroupRead(const DjiSpeedGroup_s *group, unsigned i, DjiSpeedFeedback_s *value)
{
    (void)group;
    *value = feedback[i];
}
void DjiSpeedGroupGetOutput(const DjiSpeedGroup_s *group, unsigned i, DjiSpeedOutput_s *value)
{
    (void)group;
    *value = (DjiSpeedOutput_s){.output = enabled[i] ? 123.0f : 0.0f};
}
void DjiSpeedGroupTune(DjiSpeedGroup_s *group, const DjiSpeedTuning_s *value)
{
    memcpy(applied, value, group->count * sizeof(*value));
}
void DjiSpeedGroupSet(DjiSpeedGroup_s *group, unsigned i, float rpm, bool enable)
{
    (void)group;
    (void)rpm;
    enabled[i] = enable;
}
void DjiSpeedGroupStop(DjiSpeedGroup_s *group) { (void)group; memset(enabled, 0, sizeof(enabled)); }
bool DjiSpeedGroupControl(void) { return true; }
static Friction_Telemetry_s Snapshot(void)
{
    Friction_Telemetry_s sample;
    FrictionGetTelemetry(&sample);
    return sample;
}
static void Tick(void)
{
    ++clock_ms;
    for (unsigned i = 0U; i < 3U; ++i)
    {
        if (fresh_feedback)
        {
            feedback[i] = (DjiSpeedFeedback_s){.valid = true, .last_rx_ms = clock_ms, .temperature_c = 25U};
        }
    }
    FrictionTask();
}

static void TestCommandSyntax(void)
{
    static const char *const invalid[] =
    {
        "set 7+500+500+500",
        "set 7 500+500+500",
        "set 7 1.2.3 500",
        "set +7 500 500 500",
        "set -4294967289 500 500 500",
        "set -18446744073709551609 500 500 500",
        "set 184467440737095516160 500 500 500",
        "set 7 500 500",
        "set 7 500 500 500 extra",
        "set 7 nan 500 500",
        "set 7 1e999 500 500",
        "set 7 1e-999 500 500",
        "pid 1+3+0.1+0+12000",
        "pid 1 3 0.1.0 12000",
        "pid -4294967295 3 0.1 0 12000",
        "pid -18446744073709551615 3 0.1 0 12000",
        "pid 1 3 1e-999 0 12000",
        "ramp 1000+1000",
        "ramp 1e-999"
    };
    for (unsigned i = 0U; i < sizeof(invalid) / sizeof(invalid[0]); ++i)
    {
        Friction_Telemetry_s before = Snapshot();
        FrictionUsbResult_e result = FrictionUsbExecute(invalid[i], clock_ms);
        if (result != FRICTION_USB_SYNTAX)
        {
            fprintf(stderr, "Expected SYNTAX for '%s', got %s\n", invalid[i], FrictionUsbResultName(result));
        }
        assert(result == FRICTION_USB_SYNTAX);
        assert(Snapshot().pending_mask_now == before.pending_mask_now);
        assert(Snapshot().tuning_pending_now == before.tuning_pending_now);
        Tick();
        assert(Snapshot().command_generation == before.command_generation);
        assert(Snapshot().tuning_revision == before.tuning_revision);
        assert(Snapshot().status.enabled_mask == 0U && !Snapshot().status.fault);
    }

    /* Spaces/tabs, signed rates and scientific notation remain valid. */
    assert(FrictionUsbExecute("set\t7\t+500\t5e2\t500.0 \t", clock_ms) == FRICTION_USB_QUEUED);
    Tick();
    assert(Snapshot().status.enabled_mask == 7U);
    assert(Snapshot().status.requested_rpm[0] == 500.0f);
    assert(Snapshot().status.requested_rpm[1] == 500.0f);
    uint32_t generation = Snapshot().command_generation;
    for (unsigned i = 0U; i < 249U; ++i)
    {
        Tick();
    }
    assert(Snapshot().status.command_age_ms == 250U);
    assert(FrictionUsbExecute("set 7+600+600+600", clock_ms) == FRICTION_USB_SYNTAX);
    Tick();
    assert(Snapshot().command_generation == generation);
    assert(Snapshot().status.enabled_mask == 0U);
    assert(Snapshot().status.active_fault == FRICTION_FAULT_COMMAND);

    assert(FrictionUsbExecute("off", clock_ms) == FRICTION_USB_QUEUED);
    Tick();
    assert(FrictionUsbExecute("pid\t1\t3\t1e-1\t0\t12000 \t", clock_ms) == FRICTION_USB_QUEUED);
    Tick();
    assert(applied[0].kp == 3.0f && applied[0].ki == 0.1f);
    assert(FrictionUsbExecute("ramp\t1e3 \t", clock_ms) == FRICTION_USB_QUEUED);
    Tick();
    assert(Snapshot().tuning.ramp_rpm_s == 1000.0f);
    puts("PASS: malformed USB numbers cannot queue control/tuning or renew a lease; valid numeric syntax retained");
}

static TextConsole_s parameter_console;
static void Param(const char *line,const char *expected)
{
    parameter_console.tx_count=0; parameter_console.tx_head=0; parameter_console.session=1;
    assert(FrictionParameterCommand(&parameter_console,line,clock_ms));
    char text[2048]; assert(parameter_console.tx_count<sizeof(text));
    memcpy(text,parameter_console.tx,parameter_console.tx_count);text[parameter_console.tx_count]=0;
    if(!strstr(text,expected)) fprintf(stderr,"%s: expected %s, got %s",line,expected,text);
    assert(strstr(text,expected));
}
static void TestParameters(void)
{
    const float values[13]={300,1,2,0,1500,1,2,0,1500,1,2,0,1500};
    char line[80];uint32_t before=Snapshot().tuning_revision;
    Tick();Param("param info","profile=friction count=13");Param("param read","PARAM END");
    snprintf(line,sizeof(line),"param begin 123 %lu %08lx",(unsigned long)before,(unsigned long)ParameterLinkChecksum(values,13));
    Param(line,"STAGING");
    for(unsigned i=0;i<13;++i) { uint32_t bits;memcpy(&bits,&values[i],4);
        snprintf(line,sizeof(line),"param field 123 %u %08lx",i,(unsigned long)bits);Param(line,"result=OK"); }
    Param("param commit 123","QUEUED");
    assert(Snapshot().tuning_revision==before && Snapshot().profile_pending_now);
    assert(FrictionUsbExecute("set 7 500 500 500",clock_ms)==FRICTION_USB_BUSY);
    Param("param state 123","QUEUED");Tick();
    Param("param state 123","APPLIED");
    assert(Snapshot().tuning_revision==before+1 && !Snapshot().profile_pending_now);
    assert(Snapshot().status.enabled_mask==0 && applied[0].kp==1 && applied[2].ki==2);
    Param("param read","bits=43960000");
    assert(FrictionUsbExecute("set 7 500 500 500",clock_ms)==FRICTION_USB_QUEUED);Tick();
    snprintf(line,sizeof(line),"param begin 124 %lu %08lx",(unsigned long)Snapshot().tuning_revision,(unsigned long)ParameterLinkChecksum(values,13));
    Param(line,"BUSY");assert(Snapshot().status.enabled_mask==7);
    assert(FrictionUsbExecute("off",clock_ms)==FRICTION_USB_QUEUED);Tick();
    Param(line,"STAGING");Param("param abort 124","ABORTED");
    puts("PASS production USB profile parser -> real FrictionTask whole-profile mailbox -> exact readback, running rejection");
}

int main(int argc, char **argv)
{
    bool idle_start = argc == 2 && strcmp(argv[1], "--idle") == 0;
    bool offline_start = argc == 2 && strcmp(argv[1], "--offline") == 0;
    if (argc == 2 && strcmp(argv[1], "--wrap") == 0)
    {
        clock_ms = UINT32_MAX - 5U;
    }
    RuntimeEventsInit();
    assert(FrictionInit());
    fresh_feedback = !offline_start;
    if (BENCH_FRICTION_REMOTE_ACTIVE)
    {
        assert(Snapshot().command_source == FRICTION_SOURCE_REMOTE);
        assert(FrictionUsbExecute("set 7 500 500 500", clock_ms) == FRICTION_USB_WRONG_SOURCE);
        assert(FrictionSelectSource(FRICTION_SOURCE_USB) == FRICTION_SUBMIT_ACCEPTED);
        assert(FrictionUsbExecute("off", clock_ms) == FRICTION_USB_QUEUED);
        Tick();
    }
    assert(Snapshot().command_source == FRICTION_SOURCE_USB);
    assert(Snapshot().status.enabled_mask == 0U && !enabled[0] && !enabled[1] && !enabled[2]);
    assert(!Snapshot().status.fault && !Snapshot().status.rearm_required);
    if (argc == 2 && strcmp(argv[1], "--parameters-disabled") == 0) {
        Tick(); Param("param info","writable=0");Param("param read","UNAVAILABLE");
        Param("param begin 1 0 00000000","UNAVAILABLE");return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--parameters") == 0) { TestParameters(); return 0; }
    if (argc == 2 && strcmp(argv[1], "--syntax") == 0)
    {
        Tick();
        TestCommandSyntax();
        return 0;
    }
    if (idle_start)
    {
        for (unsigned i = 0U; i < 500U; ++i) { Tick(); }
        assert(!Snapshot().status.fault && !Snapshot().status.rearm_required);
    }
    fresh_feedback = !offline_start;
    /* First USB RUN after explicit source selection and OFF. */
    assert(FrictionUsbExecute("set 7 500 500 500", clock_ms) == FRICTION_USB_QUEUED);
    Tick();
    if (offline_start)
    {
        assert(Snapshot().status.active_fault & FRICTION_FAULT_OFFLINE);
        assert(Snapshot().status.enabled_mask == 0U && Snapshot().status.rearm_required);
        fresh_feedback = true;
        assert(FrictionInit()); /* Repeated init is not fault recovery. */
        assert(FrictionUsbExecute("set 7 500 500 500", clock_ms) == FRICTION_USB_QUEUED);
        Tick();
        assert(Snapshot().status.enabled_mask == 0U && Snapshot().status.rearm_required);
        assert(FrictionUsbExecute("off", clock_ms) == FRICTION_USB_QUEUED);
        Tick();
        assert(FrictionUsbExecute("set 7 500 500 500", clock_ms) == FRICTION_USB_QUEUED);
        Tick();
        assert(Snapshot().status.enabled_mask == 7U && !Snapshot().status.fault);
        puts("PASS: direct startup RUN still requires feedback; repeated init cannot clear a fault; explicit OFF recovers");
        return 0;
    }
    assert(Snapshot().status.enabled_mask == 7U && Snapshot().status.requested_mask == 7U);
    assert(Snapshot().command_generation != 0U && Snapshot().command_received_now);
    assert(FrictionInit());
    assert(Snapshot().status.enabled_mask == 7U); /* Idempotent init cannot stop or reset a run. */
    for (unsigned i = 0U; i < 249U; ++i) { Tick(); }
    assert(Snapshot().status.command_age_ms == 250U && Snapshot().status.enabled_mask == 7U);
    Tick();
    assert(Snapshot().status.enabled_mask == 0U && Snapshot().status.rearm_required);
    assert(Snapshot().status.active_fault == FRICTION_FAULT_COMMAND);
    assert(FrictionInit());
    assert(Snapshot().status.rearm_required); /* Boot-only OFF cannot be replayed at runtime. */
    assert(FrictionUsbExecute("set 7 500 500 500", clock_ms) == FRICTION_USB_QUEUED);
    Tick();
    assert(Snapshot().status.active_fault == 0U && Snapshot().status.fault == FRICTION_FAULT_COMMAND);
    assert(Snapshot().status.enabled_mask == 0U); /* Accepted RUN cannot clear latched recovery. */
    assert(FrictionUsbExecute("off", clock_ms) == FRICTION_USB_QUEUED);
    Tick();
    assert(FrictionUsbExecute("pid 1 3 0.1 0 12000", clock_ms) == FRICTION_USB_QUEUED);
    assert(Snapshot().tuning_revision == 0U && Snapshot().tuning_pending_now);
    Tick();
    assert(Snapshot().tuning_revision == 1U && !Snapshot().tuning_pending_now);
    assert(applied[0].kp == 3.0f && Snapshot().tuning.motor[0].current_limit == 12000.0f);
    assert(FrictionUsbExecute("set 1 8000 0 0", clock_ms) == FRICTION_USB_QUEUED);
    Tick();
    assert(Snapshot().status.active_fault & FRICTION_FAULT_COMMAND);
    assert(Snapshot().status.requested_rpm[0] == 8000.0f && Snapshot().status.enabled_mask == 0U);
    assert(FrictionUsbExecute("pid 1 3 0.1 0 15000", clock_ms) == FRICTION_USB_RANGE);
    assert(FrictionUsbExecute("set 1 nan 0 0", clock_ms) == FRICTION_USB_SYNTAX);
    puts("PASS: explicit USB selection before first RUN, idle/wrapped startup, 250ms lease boundary, fault recovery OFF, atomic applied revision and unchanged range interlock");
    return 0;
}

#include "virtual_feeder.h"
#include <math.h>
FeederConfig_s FeederAssumedConfig(void)
{
    return (FeederConfig_s){.index_rad = 0.7853981633974483, .angle_kp_s=12.0f,
        .rate_kp=.22f,.rate_ki=.4f,.integral_limit=.2f,.effort_limit=.7f,
        .max_rate_rad_s=5.0f,.acceleration_rad_s2=40.0f,.position_tolerance_rad=.01f,.rate_tolerance_rad_s=.05f,
        .jam_rate_rad_s=.03f,.jam_effort=.5f,.reverse_rate_rad_s=1.5f,.max_temperature_c=70.0f,
        .max_step_ms=10U,.feedback_timeout_ms=30U,.command_timeout_ms=40U,.settle_ms=80U,
        .jam_ms=150U,.reverse_ms=120U,.move_timeout_ms=6000U,.max_retries=2U,
        .kinematics_confirmed=true,.effort_mapping_confirmed=true};
}
VirtualFeeder_s FeederAssumedPlant(void)
{
    return (VirtualFeeder_s){.inertia=.015,.damping=.04,.friction=.015,.torque_per_effort=2.0};
}
void VirtualFeederTick(VirtualFeeder_s *p, float effort, double dt)
{
    if (p->jammed) { p->rate=0.; return; }
    double applied=fmax(-1.,fmin(1.,effort))*p->torque_per_effort-p->load-p->damping*p->rate;
    double drag=p->friction*tanh(p->rate/.01);
    if (fabs(p->rate)<.0001 && fabs(applied)<p->friction) { p->rate=0.; return; }
    p->rate+=(applied-drag)/p->inertia*dt;
    p->angle+=p->rate*dt;
}

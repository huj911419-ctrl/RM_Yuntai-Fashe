#ifndef VIRTUAL_FRICTION_H
#define VIRTUAL_FRICTION_H
#include <stdint.h>
/* ASSUMED equivalent wheel model, NOT measured M3508/C620 data. */
typedef struct
{
    double angle_rad, rate_rad_s, inertia_kg_m2, damping_nm_s, coulomb_nm;
    double torque_per_raw, raw_command;
    uint32_t last_tx_ms;
} VirtualFrictionWheel_s;
extern VirtualFrictionWheel_s vf_wheel[3];
void VirtualFrictionInit(unsigned inertia_factor,unsigned disturbed);
void VirtualFrictionInputs(uint32_t now_ms,unsigned scenario);
void VirtualFrictionTick(void);
#endif

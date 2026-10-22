/* Synthetic disk model; NOT measured M3508/C620 data, not a firmware profile. */
#ifndef VIRTUAL_FEEDER_H
#define VIRTUAL_FEEDER_H
#include "feeder_control.h"
typedef struct
{
    double angle, rate, inertia, damping, friction, torque_per_effort, load;
    bool jammed;
} VirtualFeeder_s;
FeederConfig_s FeederAssumedConfig(void);
VirtualFeeder_s FeederAssumedPlant(void);
void VirtualFeederTick(VirtualFeeder_s *plant, float effort, double seconds);
#endif

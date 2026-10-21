#include "imu_pipeline.h"
#include <string.h>

bool ImuPipelineInit(ImuPipeline_s *p, const ImuPipelineConfig_s *c, Bmi088Transfer_f transfer,
                      void *context, uint32_t reference, uint32_t now)
{
    if (p == NULL || c == NULL || reference == 0U)
    {
        return false;
    }
    memset(p, 0, sizeof(*p));
    p->config = *c;
    p->reference_id = reference;
    bool sensor = Bmi088SensorInit(&p->sensor, transfer, context, now);
    bool attitude = !c->attitude_enabled || AttitudeInit(&p->attitude, &c->attitude);
    return sensor && attitude;
}

void ImuPipelineStep(ImuPipeline_s *p, uint32_t now, bool calibration_allowed)
{
    LoopStatsObserve(&p->timing, now, p->config.attitude.max_step_ms);
    if (Bmi088SensorStep(&p->sensor, now, &p->sample) && p->config.attitude_enabled)
    {
        (void)AttitudeUpdate(&p->attitude, &p->sample, now, calibration_allowed);
    }
    if (p->config.attitude_enabled)
    {
        if (p->sensor.state == BMI088_SENSOR_FAULT)
        {
            AttitudeInvalidate(&p->attitude, ATTITUDE_FAULT_SOURCE);
        }
        AttitudeCheckFresh(&p->attitude, now);
    }
}

bool ImuPipelineControlValid(const ImuPipeline_s *p, uint32_t now)
{
    return p->config.attitude_enabled && p->config.mounting_confirmed && p->sensor.state == BMI088_SENSOR_READY &&
        p->attitude.output.valid && p->attitude.output.heading_valid && p->attitude.output.yaw_continuous &&
        p->attitude.output.fault == 0U && now - p->attitude.output.sample_ms <= p->config.attitude.stale_ms;
}

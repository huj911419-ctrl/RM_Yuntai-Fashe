/** @file imu_pipeline.h
 * @brief Shared BMI088 SPI -> calibration -> attitude pipeline, no HAL/RTOS. */
#ifndef IMU_PIPELINE_H
#define IMU_PIPELINE_H
#include "bmi088_sensor.h"
#include "attitude.h"
#include "loop_stats.h"
typedef struct
{
    AttitudeConfig_s attitude;
    bool attitude_enabled;
    bool mounting_confirmed;
} ImuPipelineConfig_s;
typedef struct
{
    ImuPipelineConfig_s config;
    Bmi088Sensor_s sensor;
    Attitude_s attitude;
    ImuSample_s sample;
    LoopStats_s timing;
    uint32_t reference_id;
} ImuPipeline_s;
/** Reference ID supplied by the owner; every explicit reinit must use a NEW
 * session. Simulated and physical instances use different transfer adapters. */
bool ImuPipelineInit(ImuPipeline_s *pipeline, const ImuPipelineConfig_s *config,
                      Bmi088Transfer_f transfer, void *context, uint32_t reference_id, uint32_t now_ms);
void ImuPipelineStep(ImuPipeline_s *pipeline, uint32_t now_ms, bool calibration_allowed);
bool ImuPipelineControlValid(const ImuPipeline_s *pipeline, uint32_t now_ms);
#endif

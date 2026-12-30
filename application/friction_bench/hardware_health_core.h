/** @file hardware_health_core.h
 *  @brief Portable link-drop tracker and human-readable Chinese fault formatters.
 *         Zero HAL/RTOS/BSP dependencies. */
#ifndef HARDWARE_HEALTH_CORE_H
#define HARDWARE_HEALTH_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct
{
    bool ever_online;
    bool online;
    uint32_t drop_count;
    uint32_t offline_since_ms;
    uint32_t last_offline_ms;
    uint32_t max_outage_ms;
} HwLinkTracker_s;

/** Initialize a link tracker to never-seen offline state. */
void HwLinkTrackerInit(HwLinkTracker_s *tracker);

/** Advance link tracker with current instantaneous online status. */
void HwLinkTrackerStep(HwLinkTracker_s *tracker, bool is_online, uint32_t now_ms);

/** Return current ongoing outage duration in ms, or 0 if online or never seen. */
uint32_t HwLinkTrackerCurrentOutageMs(const HwLinkTracker_s *tracker, uint32_t now_ms);

/** Clear drop/outage history while keeping currently online links marked online. */
void HwLinkTrackerResetHistory(HwLinkTracker_s *tracker, uint32_t now_ms);

/** Return Chinese label for DT7 S1 switch (1=up, 3=middle, 2=down). */
const char *HwS1Name(uint8_t s1);

/** Return Chinese label for DT7 S2 switch (1=up, 3=middle, 2=down). */
const char *HwS2Name(uint8_t s2);

/** Format friction fault bitmask into concise Chinese tokens without splitting UTF-8. */
void HwFormatFrictionFault(uint32_t fault, char *buf, size_t size);

/** Format feeder fault bitmask into concise Chinese tokens without splitting UTF-8. */
void HwFormatFeederFault(uint32_t fault, char *buf, size_t size);

/** Format Pitch aim fault bitmask into concise Chinese tokens without splitting UTF-8. */
void HwFormatPitchFault(uint32_t fault, char *buf, size_t size);

/** Format DM MIT drive fault bitmask into concise Chinese tokens without splitting UTF-8. */
void HwFormatDmDriveFault(uint32_t fault, char *buf, size_t size);

/** Format HighTorque S2 FDCAN drive fault bitmask into concise Chinese tokens. */
void HwFormatHtDriveFault(uint32_t fault, char *buf, size_t size);

/** Format HighTorque S2 motor fault code into human-readable Chinese. */
void HwFormatHtMotorError(uint8_t fault_code, char *buf, size_t size);

/** Format HighTorque S2 operating mode code into human-readable Chinese. */
void HwFormatHtMode(uint8_t mode, char *buf, size_t size);

/** Format BMI088 sensor + attitude fault bitmasks into concise Chinese tokens. */
void HwFormatImuFault(uint32_t sensor_fault, uint32_t attitude_fault, char *buf, size_t size);

/** Format DualGimbal control fault bitmask into concise Chinese tokens. */
void HwFormatDualGimbalFault(uint32_t fault, char *buf, size_t size);

/** Format signed tenths of a degree (e.g. -5 -> "-0.5°") safely. */
void HwFormatDeciDeg(long deg10, char *buf, size_t size);

#endif

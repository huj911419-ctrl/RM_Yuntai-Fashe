/** @file motor_telemetry.h
 *  @brief Second Bluetooth mode: real-time all-motor telemetry + 1 kHz window peaks
 *         for tuning Friction (3x M3508), Feeder (DM4310), Pitch (DM4310), and Yaw (HT5036).
 *         First Bluetooth mode (bt mode hw) remains the plain-Chinese hardware health report. */
#ifndef MOTOR_TELEMETRY_H
#define MOTOR_TELEMETRY_H

#include "text_console.h"
#include <stdbool.h>
#include <stdint.h>

/** Initialize mode to BT_TELEM_HW (first Bluetooth mode). Call after HardwareHealthInit(). */
void MotorTelemetryInit(void);

/** 1 kHz window accumulator called from MotorTask. Fast-returns in BT_TELEM_HW mode. */
void MotorTelemetryStep(uint32_t now_ms);

/** Handle "bt mode ...", "bt period ...", "bt hdr", "bt param", "mstat", "motor status". */
bool MotorTelemetryConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms);

#endif /* MOTOR_TELEMETRY_H */

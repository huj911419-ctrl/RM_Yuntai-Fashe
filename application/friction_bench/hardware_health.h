/** @file hardware_health.h
 *  @brief Human-readable hardware health monitor and Bluetooth/USB summary report
 *         for friction_bench. Single-owner control sampling + read-only console. */
#ifndef HARDWARE_HEALTH_H
#define HARDWARE_HEALTH_H

#include "text_console.h"
#include <stdbool.h>
#include <stdint.h>

/** Initialize hardware link trackers and register the default status summary. */
void HardwareHealthInit(void);

/** Sample link health across remote, CAN1 friction, and CAN2 feeder/pitch.
 *  Call from MotorTask once per control tick (internally throttled to 10 ms). */
void HardwareHealthStep(uint32_t now_ms);

/** Emit the human-readable Chinese hardware health dashboard on console. */
void HardwareHealthReport(TextConsole_s *console, uint32_t now_ms);

/** Handle "hw", "check", and "hw reset" console commands; returns false if unrelated. */
bool HardwareHealthConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms);

#endif

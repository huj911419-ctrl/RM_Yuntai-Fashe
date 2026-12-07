#ifndef FIRE_TELEMETRY_H
#define FIRE_TELEMETRY_H

#include "text_console.h"
#include <stdbool.h>
#include <stdint.h>

/** Initialize 1-kHz firing telemetry window accumulator. */
void FireTelemetryInit(void);

/** Sample 1-kHz extremes across friction wheels, feeder, and pitch; motor task only. */
void FireTelemetryStep(uint32_t now_ms);

/** Handle "flog" and "flog reset" console commands; diagnostic task only. */
bool FireTelemetryConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms);

/** Return true if a 1-kHz wheel bite was detected at or after since_ms. */
bool FireTelemetryHasBiteSince(uint32_t since_ms);

#endif

#ifndef FRICTION_RECORD_DIAGNOSTICS_H
#define FRICTION_RECORD_DIAGNOSTICS_H
#include "text_console.h"
/** Bounded diagnostic queries; scope freeze only queues recorder freeze. */
bool FrictionRecordCommand(TextConsole_s *console, const char *line);
#endif

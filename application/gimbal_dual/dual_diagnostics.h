#ifndef DUAL_DIAGNOSTICS_H
#define DUAL_DIAGNOSTICS_H
#include "text_console.h"
/** Init before Cube USB/task startup; diagnostic task is the sole console owner.
 * Read-only commands use snapshots; no CAN send/queue pop, rearm or calibration. */
bool DualDiagnosticsInit(void);
bool DualDiagnosticsCommand(TextConsole_s *console, const char *line, uint32_t now_ms);
void DualDiagnosticsReport(TextConsole_s *console, uint32_t now_ms);
#endif

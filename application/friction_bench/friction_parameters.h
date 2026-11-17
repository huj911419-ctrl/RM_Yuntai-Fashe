/** @file friction_parameters.h @brief USB RAM parameter transactions. */
#ifndef FRICTION_PARAMETERS_H
#define FRICTION_PARAMETERS_H
#include "text_console.h"
bool FrictionParameterCommand(TextConsole_s *console, const char *line, uint32_t now_ms);
#endif

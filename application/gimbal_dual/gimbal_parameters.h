/** @file gimbal_parameters.h @brief Six gain RAM-only parameter transactions. */
#ifndef GIMBAL_PARAMETERS_H
#define GIMBAL_PARAMETERS_H
#include "text_console.h"
bool GimbalParameterCommand(TextConsole_s *out, const char *line, uint32_t now);
#endif

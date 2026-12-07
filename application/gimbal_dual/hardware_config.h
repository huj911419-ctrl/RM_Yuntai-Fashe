/** @file hardware_config.h
 * @brief Physical camera gimbal configuration. */
#ifndef GIMBAL_HARDWARE_CONFIG_H
#define GIMBAL_HARDWARE_CONFIG_H
#include "dual_runtime.h"

/** Selected hardware and loop parameters. IDs and joint travel are unassigned
 * on a clean checkout. Motor output requires explicit build-time selection. */
DualRuntimeConfig_s GimbalHardwareConfig(void);
#endif

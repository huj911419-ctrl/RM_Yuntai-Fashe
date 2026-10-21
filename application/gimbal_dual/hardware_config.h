/** @file hardware_config.h
 * @brief Uncommissioned physical profile. Never include virtual-hardware fixtures. */
#ifndef GIMBAL_HARDWARE_CONFIG_H
#define GIMBAL_HARDWARE_CONFIG_H
#include "dual_runtime.h"

/** Software timing/input defaults only. Motor IDs use UINT16_MAX (unassigned),
 * physical scales/gains/limits remain zero and confirmation gates remain false.
 * Filling IDs alone cannot enable outputs. No runtime flash or USB enable path. */
DualRuntimeConfig_s GimbalHardwareConfig(void);
#endif

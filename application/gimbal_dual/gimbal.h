#ifndef GIMBAL_DUAL_APPLICATION_H
#define GIMBAL_DUAL_APPLICATION_H
#include "dual_runtime.h"
bool GimbalInit(uint32_t now_ms);
/** Actual STM32 task entry; same DualRuntimeStep as host virtual hardware. */
void GimbalTask(void);
void GimbalGetStatus(DualRuntimeStatus_s *status);
#endif

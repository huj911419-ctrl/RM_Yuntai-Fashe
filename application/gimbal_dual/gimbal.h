#ifndef GIMBAL_DUAL_APPLICATION_H
#define GIMBAL_DUAL_APPLICATION_H
#include "dual_runtime.h"
#include "control_recorder.h"

/** Read-only bounded snapshots; caller never accesses the live ring. */
void GimbalRecordInfo(ControlRecordInfo_s *out);
bool GimbalRecordRead(uint32_t sequence, ControlRecordSample_s *out);
bool GimbalInit(uint32_t now_ms);
/** Actual STM32 task entry; same DualRuntimeStep as host virtual hardware. */
void GimbalTask(void);
void GimbalGetStatus(DualRuntimeStatus_s *status);
#endif

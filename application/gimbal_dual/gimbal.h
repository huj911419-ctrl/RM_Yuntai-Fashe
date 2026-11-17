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
/** Diagnostic mailbox only; control task owns application. RAM-only six gains. */
bool GimbalParameterRead(float values[6], uint32_t *revision, bool *pending);
const char *GimbalParameterAdmission(uint32_t now_ms);
const char *GimbalParameterQueue(const float values[6], uint32_t token, uint32_t revision, uint32_t now_ms);
#endif

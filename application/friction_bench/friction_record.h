/** @file friction_record.h @brief Diagnostic capture only; never motor authorization. */
#ifndef FRICTION_RECORD_H
#define FRICTION_RECORD_H
#include "friction_recorder.h"
void FrictionRecordInfo(FrictionRecordInfo_s *info);
bool FrictionRecordRead(uint32_t sequence, FrictionRecordSample_s *sample);
/** Queue a one-way diagnostic freeze, consumed by the motor task. No enable,
 * stop, fault clear, lease renewal, parameter change or runtime reset. */
bool FrictionRecordRequestFreeze(void);
#endif

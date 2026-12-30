/** @file vision_bench.h
 *  @brief DGE_hero MiniPC auto-aim glue over exclusive USB CDC for friction_bench. */
#ifndef VISION_BENCH_H
#define VISION_BENCH_H

#include "dge_vision.h"
#include "text_console.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    bool allow_track;
    bool cmd_fresh;
    DgeVisionCmd_s cmd;
} VisionBenchControlInput_s;

void VisionBenchInit(void);
void VisionBenchStep(uint32_t now_ms);
void VisionBenchGetControlInput(VisionBenchControlInput_s *out);
bool VisionBenchConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms);

#endif

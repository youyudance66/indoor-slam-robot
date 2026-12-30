#pragma once
#include "telemetry.h"

#define WHEEL_TRACE_ROWS 22u
#define WHEEL_TRACE_TEXT_CAP (4u*((20u+19u*WHEEL_TRACE_ROWS+2u)/3u)+1u)

typedef struct {
    uint32_t raw_ms;
    uint8_t fields[17];
} WheelTraceRow;
typedef struct {
    WheelTraceRow rows[WHEEL_TRACE_ROWS];
    uint64_t sequence, latest_us;
    uint32_t generation;
    unsigned next, count;
} WheelTrace;
void WheelTrace_Record(WheelTrace *trace, const Telemetry *t);
size_t WheelTrace_Encode(const WheelTrace *trace, uint64_t now_us, int64_t epoch_ns,
                         char *out, size_t cap);

#pragma once
#include "telemetry.h"
#include "probe_link.h"
#include "wheel_trace.h"
typedef struct {
    Telemetry telemetry;
    bool connected;
    uint32_t parser_errors,uart_errors,transport_errors,ack_errors;
} TelemetrySnapshot;
void TelemetryBridge_Update(const Telemetry *t,const ProbeLink *link,uint32_t now,uint32_t uart_errors,uint32_t transport_errors);
void TelemetryBridge_Read(TelemetrySnapshot *out);
void TelemetryBridge_RecordWheels(const Telemetry *t);
void TelemetryBridge_ReadWheels(WheelTrace *out);

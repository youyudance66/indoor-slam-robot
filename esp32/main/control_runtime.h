#pragma once
#include "telemetry.h"
#include "probe_link.h"
void ControlRuntime_Init(uint64_t now_ms);
void ControlRuntime_Frame(uint8_t command,const uint8_t *data,uint8_t length,uint64_t now_ms);
size_t ControlRuntime_Poll(const Telemetry *telemetry,const ProbeLink *link,uint8_t *out,size_t capacity);
void ControlRuntime_TransportFault(uint64_t now_ms);
void ControlRuntime_Report(uint64_t now_ms);

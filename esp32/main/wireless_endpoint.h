#pragma once
#include "wireless_wire.h"
typedef struct {uint32_t ticket,stop_revision;uint64_t received_ms;uint8_t op;} WirelessDispatch;
bool WirelessEndpoint_Start(void);
void WirelessEndpoint_SetStopRevision(uint32_t revision);
bool WirelessEndpoint_Take(WirelessDispatch *request);
void WirelessEndpoint_Reply(uint32_t ticket,bool accepted,uint8_t state);
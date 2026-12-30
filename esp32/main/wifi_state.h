#ifndef WIFI_STATE_H
#define WIFI_STATE_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
    bool started, online, pending;
    uint32_t next_attempt_ms, attempts, disconnects, ip_events;
    uint16_t last_reason;
    int32_t last_api_error;
} WifiState;
void WifiState_Init(WifiState *s);
void WifiState_Started(WifiState *s, uint32_t now);
bool WifiState_Poll(WifiState *s, uint32_t now);
void WifiState_Disconnected(WifiState *s, uint32_t now, uint16_t reason);
void WifiState_GotIP(WifiState *s);
void WifiState_LostIP(WifiState *s);
void WifiState_ConnectError(WifiState *s, uint32_t now, int32_t error);
#endif

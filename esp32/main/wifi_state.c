#include "wifi_state.h"
#include <string.h>
void WifiState_Init(WifiState *s) { memset(s, 0, sizeof(*s)); }
void WifiState_Started(WifiState *s, uint32_t now)
{
    s->started = true;
    s->pending = true;
    s->next_attempt_ms = now;
}
bool WifiState_Poll(WifiState *s, uint32_t now)
{
    if (!s->started || !s->pending || (int32_t)(now-s->next_attempt_ms) < 0) return false;
    s->pending = false;
    ++s->attempts;
    return true;
}
void WifiState_Disconnected(WifiState *s, uint32_t now, uint16_t reason)
{
    s->online = false;
    s->pending = true;
    s->next_attempt_ms = now+2000u;
    s->last_reason = reason;
    ++s->disconnects;
}
void WifiState_GotIP(WifiState *s)
{
    s->online = true;
    s->pending = false;
    s->last_api_error = 0;
    ++s->ip_events;
}
void WifiState_LostIP(WifiState *s) { s->online = false; }
void WifiState_ConnectError(WifiState *s, uint32_t now, int32_t error)
{
    s->online = false;
    s->pending = true;
    s->next_attempt_ms = now+2000u;
    s->last_api_error = error;
}

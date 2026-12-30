#ifndef AGENT_LIVENESS_H
#define AGENT_LIVENESS_H
#include <stdbool.h>
#include <stdint.h>
/* Each attempt owns only the ROS transport; UART ownership is unchanged. */
typedef bool (*AgentPingAttempt)(void *context, uint32_t timeout_ms);
typedef struct { uint8_t attempts, failures; } AgentPingResult;
bool AgentLiveness_Check(AgentPingAttempt probe, void *context, AgentPingResult *result);
#endif

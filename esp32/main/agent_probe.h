#ifndef AGENT_PROBE_H
#define AGENT_PROBE_H
#include <stdbool.h>
#include <stdint.h>

typedef enum { AGENT_PONG_NONE, AGENT_PONG_IN_SESSION, AGENT_PONG_OTHER_SESSION } AgentPong;
typedef bool (*AgentProbeSend)(void *context);
typedef struct {
    bool pending, lost, sent, last_ok;
    uint8_t attempts, failures, last_attempts, last_failures;
    uint64_t cycle_start_ms, attempt_end_ms, next_check_ms;
    uint32_t checks, failed_checks, retry_recoveries, last_elapsed_ms, max_elapsed_ms;
} AgentProbe;

void AgentProbe_Init(AgentProbe *probe, uint64_t now_ms);
/* Send-only callback. Receipt is handled by the normal single-owner ROS executor. */
bool AgentProbe_Poll(AgentProbe *probe, uint64_t now_ms, AgentPong pong,
                     AgentProbeSend send, void *context);
#endif

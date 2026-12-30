#ifndef AGENT_PROBE_XRCE_H
#define AGENT_PROBE_XRCE_H
#include "agent_probe.h"
/* All calls, including session creation/cleanup, belong to the ROS task. */
void AgentProbeXrce_Reset(void);
bool AgentProbeXrce_Begin(uint64_t now_ms);
bool AgentProbeXrce_Poll(uint64_t now_ms);
bool AgentProbeXrce_Pending(void);
AgentProbe AgentProbeXrce_Read(void);
#endif

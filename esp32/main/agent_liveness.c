#include "agent_liveness.h"
bool AgentLiveness_Check(AgentPingAttempt probe, void *context, AgentPingResult *result)
{
    result->attempts=0; result->failures=0;
    for (unsigned i=0; i<3; ++i) {
        ++result->attempts;
        if (probe(context,100)) return true;
        ++result->failures;
    }
    return false;
}

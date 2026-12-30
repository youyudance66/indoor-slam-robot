#include "agent_probe_xrce.h"
#include <uxr/client/client.h>
#include <uxr/client/profile/multithread/multithread.h>
#include <string.h>

static uxrSession *active_session;
static AgentProbe probe;

/* RMW hides its session. Capture its creation, without changing creation behavior. */
bool __real_uxr_create_session(uxrSession *session);
bool __wrap_uxr_create_session(uxrSession *session) {
    const bool ok=__real_uxr_create_session(session);
    active_session=ok?session:NULL;
    return ok;
}
void AgentProbeXrce_Reset(void) {
    active_session=NULL;
    memset(&probe,0,sizeof(probe));
}
bool AgentProbeXrce_Begin(uint64_t now) {
    if(!active_session || !active_session->comm || active_session->info.id<0x80)return false;
    active_session->on_pong_flag=NO_PONG_STATUS;
    AgentProbe_Init(&probe,now);
    return true;
}
static bool send_probe(void *context) {
    uxrSession *s=context;
    /* Same GET_INFO/INFO_ACTIVITY probe as the pinned client's ping.c:
       no-client-key session, stream 0, request 10, Agent object 0xfffd.
       Only send here; the existing executor consumes the INFO reply. */
    uint8_t message[]={0,0,0,0,2,1,8,0,0,10,0xff,0xfd,2,0,0,0};
    if(!s || !s->comm || s->info.id<0x80)return false;
    message[0]=s->info.id;
    UXR_LOCK_SESSION(s);
    s->on_pong_flag=NO_PONG_STATUS;
    const bool ok=s->comm->send_msg(s->comm->instance,message,sizeof(message));
    UXR_UNLOCK_SESSION(s);
    return ok;
}
bool AgentProbeXrce_Poll(uint64_t now) {
    if(!active_session)return false;
    AgentPong pong=AGENT_PONG_NONE;
    if(active_session->on_pong_flag==PONG_IN_SESSION_STATUS)pong=AGENT_PONG_IN_SESSION;
    else if(active_session->on_pong_flag!=NO_PONG_STATUS)pong=AGENT_PONG_OTHER_SESSION;
    const bool ok=AgentProbe_Poll(&probe,now,pong,send_probe,active_session);
    if(!probe.pending)active_session->on_pong_flag=NO_PONG_STATUS;
    return ok;
}
bool AgentProbeXrce_Pending(void) { return probe.pending; }
AgentProbe AgentProbeXrce_Read(void) { return probe; }

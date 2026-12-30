#include "agent_probe.h"
#include <string.h>

enum { CHECK_INTERVAL_MS=1000, ATTEMPT_MS=100, CHECK_LIMIT_MS=300, MAX_ATTEMPTS=3 };

void AgentProbe_Init(AgentProbe *p, uint64_t now) {
    memset(p,0,sizeof(*p));
    p->next_check_ms=now+CHECK_INTERVAL_MS;
}
static void attempt(AgentProbe *p, uint64_t now, AgentProbeSend send, void *context) {
    ++p->attempts;
    const uint64_t limit=p->cycle_start_ms+CHECK_LIMIT_MS;
    p->attempt_end_ms=now+ATTEMPT_MS;
    if(p->attempt_end_ms>limit)p->attempt_end_ms=limit;
    p->sent=send && send(context);
}
static bool finish(AgentProbe *p,uint64_t now,bool ok) {
    p->pending=false;p->lost=!ok;p->last_ok=ok;
    p->last_attempts=p->attempts;
    p->last_failures=ok?p->failures:p->attempts;
    p->last_elapsed_ms=now>=p->cycle_start_ms?(uint32_t)(now-p->cycle_start_ms):0;
    if(p->last_elapsed_ms>p->max_elapsed_ms)p->max_elapsed_ms=p->last_elapsed_ms;
    ++p->checks;
    if(!ok)++p->failed_checks;
    else if(p->failures)++p->retry_recoveries;
    return ok;
}
bool AgentProbe_Poll(AgentProbe *p,uint64_t now,AgentPong pong,
                     AgentProbeSend send,void *context) {
    if(p->lost)return false;
    if(!p->pending) {
        if(now<p->next_check_ms)return true;
        p->pending=true;p->attempts=p->failures=0;p->cycle_start_ms=now;
        p->next_check_ms=now+CHECK_INTERVAL_MS;
        attempt(p,now,send,context);
        return true;
    }
    /* Test the absolute bound before any reply, including after scheduling delays. */
    if(now<p->cycle_start_ms || now-p->cycle_start_ms>=CHECK_LIMIT_MS)
        return finish(p,now,false);
    if(p->sent && pong==AGENT_PONG_IN_SESSION)return finish(p,now,true);
    if(now>=p->attempt_end_ms) {
        ++p->failures;
        if(p->attempts>=MAX_ATTEMPTS)return finish(p,now,false);
        attempt(p,now,send,context);
    }
    return true;
}

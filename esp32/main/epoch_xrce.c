#include "epoch_xrce.h"
#include <uxr/client/core/session/session.h>
#include <uxr/client/util/time.h>

static EpochReply last_reply;

typedef struct {
    int64_t started_ns;
    EpochReply reply;
} SyncAttempt;

static void time_reply(uxrSession *session, int64_t client_rx_ns, int64_t agent_rx_ns,
                       int64_t agent_tx_ns, int64_t client_tx_ns, void *arg)
{
    (void)session;
    SyncAttempt *attempt=arg;
    /* The pinned client's dispatch order is t3, t1, t2, t0. An old t0 never qualifies. */
    attempt->reply=EpochSync_CheckReply(attempt->started_ns,client_rx_ns,
                                       agent_rx_ns,agent_tx_ns,client_tx_ns);
}

/* The RMW API hides its session; wrap only its sync call to validate the raw reply. */
bool __real_uxr_sync_session(uxrSession *session, int timeout);
bool __wrap_uxr_sync_session(uxrSession *session, int timeout)
{
    const uxrOnTimeFunc previous=session->on_time;
    void *const previous_context=session->on_time_args;
    SyncAttempt attempt={0};
    uxr_set_time_callback(session,time_reply,&attempt);
    attempt.started_ns=uxr_nanos();
    const bool received=__real_uxr_sync_session(session,timeout);
    uxr_set_time_callback(session,previous,previous_context);
    last_reply=received?attempt.reply:(EpochReply){0};
    session->synchronized=last_reply.status==EPOCH_REPLY_OK;
    if (session->synchronized) session->time_offset=last_reply.client_offset_ns;
    return session->synchronized;
}

EpochReply EpochXrce_LastReply(void)
{
    return last_reply;
}

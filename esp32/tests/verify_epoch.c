#include "epoch_sync.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    EpochSync c={0};
    assert(EpochSync_ShouldAttempt(&c,60000,0));
    assert(!EpochSync_ShouldAttempt(&c,259999,60000));
    assert(EpochSync_ShouldAttempt(&c,260000,60000));
    assert(!EpochSync_ShouldAttempt(&c,59000,60000));
    const int64_t host=1797240000000000000LL;
    assert(EpochSync_CheckReply(1000, 2000, host, host, 900).status == EPOCH_REPLY_UNMATCHED);
    assert(EpochSync_CheckReply(1000, 20002000, host, host, 1000).status == EPOCH_REPLY_SLOW);
    assert(!EpochSync_Record(&c,true,260000,279000,280001,host));
    assert(!c.valid_until_us);
    assert(EpochSync_Record(&c,true,460000,470000,470400,host));
    assert(!EpochSync_ShouldAttempt(&c,30470399,460000));
    assert(EpochSync_ShouldAttempt(&c,30470400,460000));
    assert(!EpochSync_ShouldAttempt(&c,31470399,30470400));
    assert(EpochSync_ShouldAttempt(&c,31470400,30470400));
    assert(!EpochSync_ShouldAttempt(&c,60470399,60400000));
    assert(EpochSync_ShouldAttempt(&c,60470399,60270399));
    assert(!EpochSync_ShouldAttempt(&c,60599999,60400000));
    assert(EpochSync_ShouldAttempt(&c,60600000,60400000));
    /* Deterministic timing model: two missed replies, third received valid. */
    c=(EpochSync){0};
    unsigned tries=0;
    for(uint64_t now=60000;now<=500000;now+=10000) {
        static uint64_t last;
        if(EpochSync_ShouldAttempt(&c, now,last)) {
            last=now;
            if(++tries==3) {
                assert(now==460000);
                assert(EpochSync_Record(&c,true,now,now+5000,now+5200,host));
            }
        }
    }
    assert(tries==3 && c.valid_until_us);
    puts("PASS: initial/acquisition/refresh/expiry retry cadence; old and slow replies stay rejected.");
}

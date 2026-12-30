#include "epoch_sync.h"

// 没有有效 ROS 时基时加快重试，正常时按续期间隔运行。时钟恢复与 Wi-Fi 是否丢包是两件事。
bool EpochSync_ShouldAttempt(const EpochSync *clock, uint64_t now_us, uint64_t last_attempt_us)
{
    if (clock->valid_until_us > now_us && clock->valid_until_us-now_us > 30000000ULL)
        return false;
    if (!last_attempt_us) return true;
    const bool valid = now_us/1000 < clock->valid_until_us/1000;
    const uint64_t retry_us = valid ? 1000000ULL : 200000ULL;
    return now_us >= last_attempt_us && now_us-last_attempt_us >= retry_us;
}

EpochReply EpochSync_CheckReply(int64_t start_ns, int64_t client_rx_ns,
                               int64_t agent_rx_ns, int64_t agent_tx_ns,
                               int64_t client_tx_ns)
{
    if (start_ns < 0 || client_tx_ns < 0 || client_rx_ns < client_tx_ns)
        return (EpochReply){.status=EPOCH_REPLY_INVALID};
    EpochReply sample={.rtt_ns=(uint64_t)(client_rx_ns-client_tx_ns)};
    if (client_tx_ns < start_ns) sample.status=EPOCH_REPLY_UNMATCHED;
    else if ((uint64_t)(client_rx_ns-start_ns) > EPOCH_SYNC_MAX_US*UINT64_C(1000))
        sample.status=EPOCH_REPLY_SLOW;
    else if (agent_rx_ns <= INT64_C(1000000000000000000) || agent_tx_ns < agent_rx_ns ||
             (uint64_t)(agent_tx_ns-agent_rx_ns) > sample.rtt_ns)
        sample.status=EPOCH_REPLY_INVALID;
    else {
        sample.status=EPOCH_REPLY_OK;
        /* Midpoint estimate; avoid adding two absolute epoch timestamps. */
        sample.client_offset_ns=(client_tx_ns+(int64_t)(sample.rtt_ns/2))-
            (agent_rx_ns+(agent_tx_ns-agent_rx_ns)/2);
    }
    return sample;
}

// 只有经匹配且时间检查合格的回复才能更新时钟映射；拒绝用长延迟回复覆盖当前估计。
bool EpochSync_Record(EpochSync *clock, bool ok, uint64_t start_us,
                      uint64_t pre_us, uint64_t post_us, int64_t epoch_ns)
{
    if (!ok || pre_us < start_us || post_us < pre_us ||
        post_us-start_us > EPOCH_SYNC_MAX_US || post_us-pre_us > EPOCH_SYNC_MAX_READ_US ||
        post_us > INT64_MAX/1000 || epoch_ns <= INT64_C(1000000000000000000)) return false;
    const uint64_t local_us=pre_us+(post_us-pre_us)/2;
    const int64_t offset=epoch_ns-(int64_t)(local_us*1000);
    if (offset <= 0) return false;
    clock->offset_ns=offset;
    clock->valid_until_us=post_us+EPOCH_SYNC_VALID_US;
    return true;
}

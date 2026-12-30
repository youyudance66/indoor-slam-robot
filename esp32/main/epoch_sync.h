#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { EPOCH_SYNC_MAX_US = 20000, EPOCH_SYNC_MAX_READ_US = 1000 };
#define EPOCH_SYNC_VALID_US UINT64_C(60000000)

typedef enum {
    EPOCH_REPLY_NONE, EPOCH_REPLY_OK, EPOCH_REPLY_UNMATCHED,
    EPOCH_REPLY_SLOW, EPOCH_REPLY_INVALID
} EpochReplyStatus;

typedef struct {
    EpochReplyStatus status;
    uint64_t rtt_ns;
    int64_t client_offset_ns;
} EpochReply;

typedef struct {
    int64_t offset_ns;
    uint64_t valid_until_us;
} EpochSync;

/* Fast acquisition only while no valid epoch exists. Healthy refresh keeps its cadence. */
bool EpochSync_ShouldAttempt(const EpochSync *clock, uint64_t now_us, uint64_t last_attempt_us);

EpochReply EpochSync_CheckReply(int64_t start_ns, int64_t client_rx_ns,
                               int64_t agent_rx_ns, int64_t agent_tx_ns,
                               int64_t client_tx_ns);
bool EpochSync_Record(EpochSync *clock, bool ok, uint64_t start_us,
                      uint64_t pre_us, uint64_t post_us, int64_t epoch_ns);

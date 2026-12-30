#include "probe_link.h"
#include <string.h>

static uint32_t u32(const uint8_t *p) { return (uint32_t)Robot_GetI32(p); }

static void complete(ProbeLink *p)
{
    if (p->waiting && p->pending_ack && p->pending_data) {
        if (p->pending_command == CMD_INFO) {
            p->info_roundtrip = true;
            p->info_ack_ms = p->now_ms;
        } else {
            p->query_roundtrip = true;
            p->query_ack_ms = p->now_ms;
        }
        p->waiting = false;
        ++p->completed_requests;
    }
}

static void frame(void *context, uint8_t command, const uint8_t *data, uint8_t length)
{
    ProbeLink *p = context;
    if (command == MSG_INFO) {
        if (length != sizeof(p->info)) { ++p->malformed_frames; return; }
        memcpy(p->info, data, length);
        p->have_info = true; p->info_ms = p->now_ms; ++p->info_frames;
        if (p->waiting && p->pending_command == CMD_INFO) p->pending_data = true;
    } else if (command == MSG_STATUS) {
        if (length != sizeof(p->status)) { ++p->malformed_frames; return; }
        memcpy(p->status, data, length);
        p->have_status = true; p->status_ms = p->now_ms; ++p->status_frames;
        if (p->waiting && p->pending_command == CMD_QUERY) p->pending_data = true;
    } else if (command == MSG_ACK) {
        if (length != 2) { ++p->malformed_frames; return; }
        if (p->waiting && data[0] == p->pending_command) {
            if (data[1] == REPLY_OK) p->pending_ack = true;
            else { ++p->ack_rejections; p->waiting = false; }
        }
    } else if (command == MSG_IMU) {
        if (length != 40) { ++p->malformed_frames; return; }
        ++p->imu_frames;
    } else if (command == MSG_MOTION) {
        if (length != 24) { ++p->malformed_frames; return; }
        ++p->motion_frames;
    }
    if (p->observer && (command == MSG_ACK || command == MSG_STATUS || command == MSG_INFO ||
                        command == MSG_IMU || command == MSG_MOTION))
        p->observer(p->observer_context, command, data, length);
    complete(p);
}

void ProbeLink_Init(ProbeLink *p)
{
    memset(p, 0, sizeof(*p));
    RobotParser_Init(&p->parser, frame, p);
}

size_t ProbeLink_Query(ProbeLink *p, uint8_t command, uint32_t now,
                       uint8_t *out, size_t capacity)
{
    if (p->waiting || (command != CMD_QUERY && command != CMD_INFO)) return 0;
    size_t size = RobotFrame_Encode(command, NULL, 0, out, capacity);
    if (size != 0) {
        p->waiting = true; p->pending_ack = false; p->pending_data = false;
        p->pending_command = command; p->sent_ms = now;
    }
    return size;
}

void ProbeLink_Tick(ProbeLink *p, uint32_t now)
{
    p->now_ms = now;
    RobotParser_Expire(&p->parser, now);
    if (p->waiting && (uint32_t)(now-p->sent_ms) > 400) {
        p->waiting = false;
        ++p->ack_timeouts;
    }
}

void ProbeLink_Feed(ProbeLink *p, const uint8_t *bytes, size_t size, uint32_t now)
{
    ProbeLink_Tick(p, now);
    for (size_t i = 0; i < size; ++i) RobotParser_Feed(&p->parser, bytes[i], now);
}

bool ProbeLink_Connected(const ProbeLink *p, uint32_t now)
{
    return p->have_info && p->have_status && p->info_roundtrip && p->query_roundtrip &&
           p->info[0] == 1 && u32(p->info+28) >= 0x00010100u &&
           (uint32_t)(now-p->status_ms) <= 500 &&
           (uint32_t)(now-p->info_ms) <= 3000 &&
           (uint32_t)(now-p->info_ack_ms) <= 3000 &&
           (uint32_t)(now-p->query_ack_ms) <= 3000;
}

bool ProbeLink_Stationary(const ProbeLink *p)
{
    const uint8_t *s = p->status;
    return p->have_status && !(Robot_GetU16(s+4) & 2u) && Robot_GetU16(s+6) == 0 &&
           Robot_GetI16(s+8) == 0 && Robot_GetI16(s+10) == 0 &&
           Robot_GetI16(s+12) == 0 && Robot_GetI16(s+14) == 0 &&
           Robot_GetI16(s+38) == 0 && Robot_GetI16(s+40) == 0;
}

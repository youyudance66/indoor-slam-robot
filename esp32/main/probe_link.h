#pragma once
#include <stdbool.h>
#include "robot_protocol.h"

typedef struct {
    RobotParser parser;
    RobotFrameHandler observer;
    void *observer_context;
    uint8_t info[36], status[60];
    bool have_info, have_status, waiting, pending_ack, pending_data;
    bool info_roundtrip, query_roundtrip;
    uint8_t pending_command;
    uint32_t now_ms, sent_ms, info_ms, status_ms, info_ack_ms, query_ack_ms;
    uint32_t info_frames, status_frames, imu_frames, motion_frames;
    uint32_t completed_requests, ack_rejections, ack_timeouts, malformed_frames;
} ProbeLink;

void ProbeLink_Init(ProbeLink *link);
size_t ProbeLink_Query(ProbeLink *link, uint8_t command, uint32_t now_ms,
                       uint8_t *out, size_t capacity);
void ProbeLink_Feed(ProbeLink *link, const uint8_t *bytes, size_t size, uint32_t now_ms);
void ProbeLink_Tick(ProbeLink *link, uint32_t now_ms);
bool ProbeLink_Connected(const ProbeLink *link, uint32_t now_ms);
bool ProbeLink_Stationary(const ProbeLink *link);

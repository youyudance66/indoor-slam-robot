#pragma once
#include "control_gate.h"
typedef struct {
    bool online;
    uint64_t epoch_valid_until_ms;
    int64_t epoch_offset_ns;
    uint64_t progress_ms;
    uint32_t loss_revision,command_revision;
    ControlReason loss_reason;
    ControlCommand command;
} ControlMailbox;
void ControlBridge_Network(bool online,uint64_t epoch_valid_until_ms,int64_t epoch_offset_ns,uint64_t progress_ms);
void ControlBridge_Command(const ControlCommand *command);
void ControlBridge_Read(ControlMailbox *out);
void ControlBridge_PublishStopTrace(const ControlStopTrace *trace);
void ControlBridge_ReadStopTrace(ControlStopTrace *out);

#include "control_bridge.h"
#include "freertos/FreeRTOS.h"
static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static ControlMailbox mailbox;
static ControlStopTrace stop_trace;
void ControlBridge_PublishStopTrace(const ControlStopTrace *trace){
    portENTER_CRITICAL(&lock);stop_trace=*trace;portEXIT_CRITICAL(&lock);
}
void ControlBridge_ReadStopTrace(ControlStopTrace *out){
    portENTER_CRITICAL(&lock);*out=stop_trace;portEXIT_CRITICAL(&lock);
}
void ControlBridge_Network(bool online,uint64_t valid_until_ms,int64_t offset,uint64_t ms){
    portENTER_CRITICAL(&lock);
    /* A renewal cannot hide expiry between polls. Record each loss just once. */
    if((mailbox.online && !online) || (mailbox.progress_ms<mailbox.epoch_valid_until_ms &&
       (ms>=valid_until_ms || ms>=mailbox.epoch_valid_until_ms))){
        ++mailbox.loss_revision;
        mailbox.loss_reason=mailbox.online && !online?CONTROL_ROS_OFFLINE:CONTROL_EPOCH_INVALID;
    }
    mailbox.online=online;mailbox.epoch_valid_until_ms=valid_until_ms;
    mailbox.epoch_offset_ns=offset;mailbox.progress_ms=ms;
    portEXIT_CRITICAL(&lock);
}
void ControlBridge_Command(const ControlCommand *command){
    portENTER_CRITICAL(&lock);mailbox.command=*command;++mailbox.command_revision;portEXIT_CRITICAL(&lock);
}
void ControlBridge_Read(ControlMailbox *out){portENTER_CRITICAL(&lock);*out=mailbox;portEXIT_CRITICAL(&lock);}

#include "telemetry_bridge.h"
#include "freertos/FreeRTOS.h"
static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static TelemetrySnapshot snapshot;
static WheelTrace wheels;
// 轮端跟踪和遥测快照分别上锁，读取其中一份不阻塞另一份的临界区。
static portMUX_TYPE wheel_lock=portMUX_INITIALIZER_UNLOCKED;
void TelemetryBridge_RecordWheels(const Telemetry *t){
    portENTER_CRITICAL(&wheel_lock);WheelTrace_Record(&wheels,t);portEXIT_CRITICAL(&wheel_lock);
}
void TelemetryBridge_ReadWheels(WheelTrace *out){
    portENTER_CRITICAL(&wheel_lock);*out=wheels;portEXIT_CRITICAL(&wheel_lock);
}
// 先生成完整快照，再在临界区整体替换，避免发布端读到混合版本。
void TelemetryBridge_Update(const Telemetry *t,const ProbeLink *p,uint32_t now,uint32_t ue,uint32_t te){
    TelemetrySnapshot next={.telemetry=*t,.connected=ProbeLink_Connected(p,now),
      .parser_errors=p->parser.bad_checksum+p->parser.bad_length+p->parser.timed_out+p->malformed_frames,
      .uart_errors=ue,.transport_errors=te,.ack_errors=p->ack_timeouts+p->ack_rejections};
    portENTER_CRITICAL(&lock);snapshot=next;portEXIT_CRITICAL(&lock);
}
// 读者只复制，不在锁内解析或发布 ROS 消息。
void TelemetryBridge_Read(TelemetrySnapshot *out){portENTER_CRITICAL(&lock);*out=snapshot;portEXIT_CRITICAL(&lock);}

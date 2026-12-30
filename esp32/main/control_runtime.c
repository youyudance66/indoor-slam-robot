#include "control_runtime.h"
#include "control_gate.h"
#include "lidar_bridge.h"
#include "control_console.h"
#include "control_bridge.h"
#include "wifi_probe.h"
#include "wireless_endpoint.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
static ControlGate gate;
static ControlConsole console;
static uint32_t challenge,stop_revision,command_revision,loss_revision;
static bool usb_ready;
static ControlState reported_state;
static bool reported_armed;
static uint32_t last_generation;
static bool last_uart_connected;
static uint32_t nonce(void){uint32_t n=esp_random();return n?n:1;}
void ControlRuntime_Init(uint64_t now){
    ControlGate_Init(&gate,now);challenge=nonce();stop_revision=gate.stop_revision;
    WirelessEndpoint_SetStopRevision(stop_revision);
    reported_state=gate.state;reported_armed=false;
    last_generation=0;last_uart_connected=false;
    /* The nonblocking USB VFS has no RX bytes until the driver's ring exists. */
    usb_serial_jtag_driver_config_t config=USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    config.tx_buffer_size=4096; /* Buffer a telemetry burst without waiting for the host. */
    esp_err_t error=usb_serial_jtag_driver_install(&config);
    usb_ready=error==ESP_OK;
    if(usb_ready)usb_serial_jtag_vfs_use_driver();
    else printf("CONTROL_USB_INIT: {\"error\":%d}\n",(int)error);
}
void ControlRuntime_Frame(uint8_t command,const uint8_t *data,uint8_t length,uint64_t now){
    if(command==MSG_ACK && length==2)ControlGate_Ack(&gate,data[0],data[1],now);
}
void ControlRuntime_TransportFault(uint64_t now){ControlGate_Stop(&gate,CONTROL_TRANSPORT,now);}
size_t ControlRuntime_Poll(const Telemetry *t,const ProbeLink *link,uint8_t *out,size_t capacity){
    ControlMailbox mailbox;ControlBridge_Read(&mailbox);
    /* The ROS task can write newer timestamps while the UART batch is decoded. */
    const uint64_t now=(uint64_t)esp_timer_get_time()/1000;
    const uint8_t *s=t->status.data;
#ifdef ROBOT_GUARDED_MOTION
    LidarGuardViews views=LidarBridge_GuardViews(now);
    RearLidarView rear=views.rear;
#else
    RearLidarView rear=LidarBridge_GuardRead(now);
#endif
    const bool wifi_online=WifiProbe_IsOnline();
    // 控制门只读取本轮汇总状态，包含 ROS 进度、UART 反馈和雷达可用性。
    ControlView view={.now_ms=now,.epoch_ns=mailbox.epoch_offset_ns>0?(uint64_t)mailbox.epoch_offset_ns+now*1000000ULL:0,
        .ros_progress_ms=mailbox.progress_ms,.ros_online=mailbox.online && wifi_online,.wifi_offline=!wifi_online,.epoch_valid=now<mailbox.epoch_valid_until_ms,
        .uart_connected=t->clock_valid && t->motion.have && t->status.have &&
            ProbeLink_Connected(link,(uint32_t)now) && now*1000>=t->motion.sample_us && now*1000-t->motion.sample_us<=200000,
        .motion_local_ms=t->motion.received_us/1000,.status_local_ms=t->status.received_us/1000,
        .generation=t->generation,.motion_tick=t->motion.raw_ms,.rear_ready=rear.ready,.rear_revision=rear.revision,
#ifdef ROBOT_GUARDED_MOTION
        .front_ready=views.front.ready,.front_revision=views.front.revision,
        .turn_ready=views.turn.ready,.turn_revision=views.turn.revision,
#endif
        .flags=Robot_GetU16(s+4),.faults=Robot_GetU16(s+6),
        .speed_left=Robot_GetI16(s+8),.speed_right=Robot_GetI16(s+10),
        .target_left=Robot_GetI16(s+12),.target_right=Robot_GetI16(s+14),
        .duty_left=Robot_GetI16(s+38),.duty_right=Robot_GetI16(s+40)};
    // 底板时钟换代或 UART 反馈中断会作废当前会话，并标记当前缓存的速度已处理。
    if(view.generation!=last_generation || (last_uart_connected && !view.uart_connected)){
        ControlGate_Stop(&gate,view.generation!=last_generation?CONTROL_RESET:CONTROL_FEEDBACK_STALE,now);
        command_revision=mailbox.command_revision;
    }
    last_generation=view.generation;last_uart_connected=view.uart_connected;
    if(mailbox.loss_revision!=loss_revision){
        loss_revision=mailbox.loss_revision;ControlGate_Stop(&gate,wifi_online?mailbox.loss_reason:CONTROL_WIFI_OFFLINE,now);
        command_revision=mailbox.command_revision;
    }
    if(usb_ready){
        uint8_t bytes[64];int count=usb_serial_jtag_read_bytes(bytes,sizeof(bytes),0);
        for(int i=0;i<count;i++){
            uint32_t input_token=0;ConsoleAction action=ControlConsole_Byte(&console,bytes[i],&input_token);
            if(action==CONSOLE_STOP){
                ControlGate_Stop(&gate,CONTROL_LOCAL_STOP,now);
                puts("CONTROL_USB: {\"action\":\"STOP\",\"accepted\":true}");
            }
            else if(action==CONSOLE_ARM){
                bool accepted=input_token==challenge && ControlGate_Arm(&gate,&view,nonce());
                printf("CONTROL_USB: {\"action\":\"ARM\",\"accepted\":%s}\n",accepted?"true":"false");
                if(accepted){challenge=nonce();command_revision=mailbox.command_revision;}
            }else if(action==CONSOLE_INVALID)puts("CONTROL_USB: {\"action\":\"INVALID\",\"accepted\":false}");
        }
    }
    WirelessDispatch request;
    // 远端 ARM 须匹配最近一次停车版本，避免停车前排队的请求随后使能底板。
    if(WirelessEndpoint_Take(&request)){
        bool accepted=false;
        if(WirelessWire_Fresh(now,request.received_ms)){
            if(request.op==WIRELESS_STATUS)accepted=true;
            else if(request.op==WIRELESS_STOP){ControlGate_Stop(&gate,CONTROL_LOCAL_STOP,now);accepted=true;}
            else if(request.op==WIRELESS_ARM && request.stop_revision==gate.stop_revision){
                accepted=ControlGate_Arm(&gate,&view,nonce());
                if(accepted){challenge=nonce();command_revision=mailbox.command_revision;}
            }
        }
        WirelessEndpoint_Reply(request.ticket,accepted,(uint8_t)gate.state+1);
    }
    // 只消费版本号变化后的速度消息；重复轮询不算命令续期。
    if(mailbox.command_revision!=command_revision){
        command_revision=mailbox.command_revision;ControlGate_Command(&gate,&view,&mailbox.command);
    }
    size_t n=ControlGate_Tick(&gate,&view,out,capacity);
    // 停车后更新控制端的版本和 USB 令牌，并丢弃尚未消费的旧速度。
    if(gate.stop_revision!=stop_revision){
        if(gate.trace_stop.revision==gate.stop_revision)ControlBridge_PublishStopTrace(&gate.trace_stop);
        stop_revision=gate.stop_revision;challenge=nonce();console.used=0;console.invalid=false;
        WirelessEndpoint_SetStopRevision(stop_revision);
        command_revision=mailbox.command_revision;
    }
    if(gate.state!=reported_state || gate.seen_armed!=reported_armed){
        reported_state=gate.state;reported_armed=gate.seen_armed;
        ControlRuntime_Report(now);
    }
    return n;
}
void ControlRuntime_Report(uint64_t now){
    printf("CONTROL: {\"uptime_ms\":%" PRIu64 ",\"state\":\"%s\",\"reason\":\"%s\",\"usb_ready\":%s,"
        "\"arm_challenge\":\"%08" PRIX32 "\",\"session\":%" PRIu32 ",\"seen_armed\":%s,"
        "\"accepted\":%" PRIu32 ",\"rejected\":%" PRIu32 ",\"velocity_tx\":%" PRIu32 ","
        "\"ack_timeouts\":%" PRIu32 ",\"ack_rejections\":%" PRIu32 ",\"deadline_ms\":%" PRIu32 ","
        "\"last_ack_reject_command\":%d,\"last_ack_reject_result\":%d,"
        "\"reject_detail\":\"%s\",\"reject_stamp_age_us\":%" PRId64 ",\"reject_rx_age_ms\":%" PRId64 "}\n",
        now,ControlGate_StateName(gate.state),ControlGate_ReasonName(gate.reason),usb_ready?"true":"false",challenge,
        gate.session,gate.seen_armed?"true":"false",gate.accepted,gate.rejected,gate.velocity_tx,gate.ack_timeouts,gate.ack_rejections,gate.deadline,
        gate.ack_rejections?(int)gate.last_ack_reject_command:-1,gate.ack_rejections?(int)gate.last_ack_reject_result:-1,
        ControlGate_RejectName(gate.reject_detail),gate.reject_stamp_age_us,gate.reject_rx_age_ms);
}

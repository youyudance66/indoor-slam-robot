#include "control_gate.h"
#include "robot_protocol.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Leave time for UART transfer and STM32 dispatch before the fixed deadline. */
enum { VELOCITY_TX_MIN_REMAINING_MS = 20 };

static bool fresh(uint64_t now,uint64_t then){return now>=then && now-then<=200;}
// 发车前同时检查底板状态和遥测新鲜度，收到过历史状态不代表底板当前可以使能。
static bool healthy(const ControlView *v){
    return v->ros_online && v->epoch_valid && v->epoch_ns>1000000000000000000ULL &&
        fresh(v->now_ms,v->ros_progress_ms) && v->uart_connected &&
        fresh(v->now_ms,v->motion_local_ms) && fresh(v->now_ms,v->status_local_ms);
}
static bool outputs_zero(const ControlView *v){
    return !(v->flags&2u) && !v->target_left && !v->target_right && !v->duty_left && !v->duty_right;
}
void ControlGate_Init(ControlGate *g,uint64_t now){
    memset(g,0,sizeof(*g));g->state=CONTROL_STOPPING;g->reason=CONTROL_BOOT;
    g->stop_ms=now;g->stop_revision=1;
}
void ControlGate_Stop(ControlGate *g,ControlReason reason,uint64_t now){
    if(g->state==CONTROL_STOPPING)return;
    if(g->state!=CONTROL_DISARMED){
        g->trace_stop=(ControlStopTrace){.stop_ms=now,.rx_ms=g->trace_rx_ms,
            .accept_ms=g->trace_accept_ms,.velocity_ack_ms=g->trace_velocity_ack_ms,
            .revision=g->stop_revision+1u,.reason=reason,.phase=g->state,
            .reject=reason==CONTROL_BAD_INPUT?g->reject_detail:CONTROL_REJECT_NONE};
    }
    g->state=CONTROL_STOPPING;g->reason=reason;g->waiting=false;g->seen_armed=false;
    g->stop_stage=0;g->stop_ms=now;g->next_tx_ms=now;g->last_stamp_ns=0;
    g->v_mm_s=g->w_mrad_s=0;++g->stop_revision;
}
// 网关先准备新控制会话，再由串口状态机向底板发请求；ARM 请求到达与电机允许输出是两个阶段。
bool ControlGate_Arm(ControlGate *g,const ControlView *v,uint32_t session){
    if(g->state!=CONTROL_DISARMED || !session || !healthy(v) || v->faults ||
       !outputs_zero(v) || abs(v->speed_left)>20 || abs(v->speed_right)>20)return false;
#ifdef ROBOT_REAR_TRIAL
    if(!v->rear_ready)return false;
    g->rear_revision=v->rear_revision;g->rear_end_ms=0;
#endif
#ifdef ROBOT_GUARDED_MOTION
    g->axis=AXIS_NONE;g->axis_finished=false;g->direction_revision=0;
#endif
    g->trace_rx_ms=g->trace_accept_ms=g->trace_velocity_ack_ms=0;
    g->state=CONTROL_SESSION;g->session=session;g->generation=v->generation;
    g->arm_local_ms=v->now_ms;g->arm_epoch_ns=v->epoch_ns;
    g->epoch_offset_ns=(int64_t)v->epoch_ns-(int64_t)(v->now_ms*1000000ULL);
    g->waiting=false;g->seen_armed=false;g->sequence=0;g->last_stamp_ns=g->last_tx_stamp_ns=0;g->next_tx_ms=v->now_ms;
    return true;
}
static void safety(ControlGate *g,const ControlView *v){
    if(g->state==CONTROL_DISARMED || g->state==CONTROL_STOPPING)return;
#ifdef ROBOT_REAR_TRIAL
    if(!v->rear_ready || v->rear_revision!=g->rear_revision){ControlGate_Stop(g,CONTROL_REAR_LIDAR,v->now_ms);return;}
    if(g->rear_end_ms && v->now_ms>=g->rear_end_ms){ControlGate_Stop(g,CONTROL_REAR_TIME_LIMIT,v->now_ms);return;}
#endif
#ifdef ROBOT_GUARDED_MOTION
    if(g->axis==AXIS_FORWARD && (!v->front_ready || v->front_revision!=g->direction_revision)){
        ControlGate_Stop(g,CONTROL_FRONT_LIDAR,v->now_ms);return;
    }
    if(g->axis==AXIS_LEFT && (!v->turn_ready || v->turn_revision!=g->direction_revision)){
        ControlGate_Stop(g,CONTROL_TURN_LIDAR,v->now_ms);return;
    }
#endif
    if(v->generation!=g->generation){ControlGate_Stop(g,CONTROL_RESET,v->now_ms);return;}
    if(!v->uart_connected || !fresh(v->now_ms,v->motion_local_ms) || !fresh(v->now_ms,v->status_local_ms)){
        ControlGate_Stop(g,CONTROL_FEEDBACK_STALE,v->now_ms);return;
    }
    int64_t offset=(int64_t)v->epoch_ns-(int64_t)(v->now_ms*1000000ULL);
    int64_t change=offset-g->epoch_offset_ns;
    if(!healthy(v) || change>20000000 || change < -20000000){
        ControlReason reason=v->wifi_offline?CONTROL_WIFI_OFFLINE:
            !v->ros_online?CONTROL_ROS_OFFLINE:
            (!v->epoch_valid || v->epoch_ns<=1000000000000000000ULL)?CONTROL_EPOCH_INVALID:
            !fresh(v->now_ms,v->ros_progress_ms)?CONTROL_ROS_PROGRESS_TIMEOUT:CONTROL_EPOCH_SHIFT;
        ControlGate_Stop(g,reason,v->now_ms);return;
    }
    if(v->faults){ControlGate_Stop(g,CONTROL_BOARD_FAULT,v->now_ms);return;}
    if(g->state==CONTROL_WAIT_INPUT || g->state==CONTROL_ACTIVE){
        if(v->flags&2u)g->seen_armed=true;
        else if(g->seen_armed || v->now_ms-g->arm_ack_ms>=200){ControlGate_Stop(g,CONTROL_BOARD_DISARMED,v->now_ms);return;}
    }
    if(g->waiting && v->now_ms-g->pending_ms>=100){++g->ack_timeouts;ControlGate_Stop(g,CONTROL_ACK_TIMEOUT,v->now_ms);return;}
    if((g->state==CONTROL_ACTIVE && v->now_ms>=g->expires_ms) ||
       (g->state==CONTROL_WAIT_INPUT && v->now_ms-g->arm_ack_ms>=300))ControlGate_Stop(g,CONTROL_INPUT_EXPIRED,v->now_ms);
}
static ControlRejectDetail reject_detail(const ControlGate *g,const ControlView *v,const ControlCommand *c){
    if(!c->base_link)return CONTROL_REJECT_FRAME;
    if(c->received_ms<=g->arm_local_ms || c->stamp_ns<=g->arm_epoch_ns)return CONTROL_REJECT_PRE_ARM;
    if(c->received_ms>v->now_ms)return CONTROL_REJECT_RX_AFTER_POLL;
    if(c->stamp_ns<=g->last_stamp_ns)return CONTROL_REJECT_REPLAY;
    if(c->stamp_ns>v->epoch_ns)return CONTROL_REJECT_FUTURE_STAMP;
    if(v->epoch_ns-c->stamp_ns>200000000ULL)return CONTROL_REJECT_STALE_STAMP;
    for(unsigned i=0;i<3;i++)if(!isfinite(c->linear[i]) || !isfinite(c->angular[i]))return CONTROL_REJECT_NONFINITE;
    if(c->linear[1]!=0 || c->linear[2]!=0 || c->angular[0]!=0 || c->angular[1]!=0)return CONTROL_REJECT_AXES;
#ifndef ROBOT_GUARDED_MOTION
    if(fabs(c->linear[0])>0.1 || fabs(c->angular[2])>1.0)return CONTROL_REJECT_LIMIT;
#endif
#ifdef ROBOT_GUARDED_MOTION
    const double x=c->linear[0], w=c->angular[2];
    /* Add only the pure left setpoint verified on the restrained bench. */
    const bool tested_left_rate=x==0 && fabs(w-1.171)<=.000001;
    if(x < -.090001 || x > .090001 || w < 0 || (w > .900001 && !tested_left_rate) || (x!=0 && w!=0) ||
       ((x>0 && x<.0005) || (w>0 && w<.0005)))return CONTROL_REJECT_LIMIT;
    const int axis=x<0?AXIS_REVERSE:x>0?AXIS_FORWARD:w>0?AXIS_LEFT:AXIS_NONE;
    if(axis!=AXIS_NONE && (g->axis_finished || (g->axis!=AXIS_NONE && (int)g->axis!=axis)))
        return CONTROL_REJECT_LIMIT;
#elif defined(ROBOT_REAR_TRIAL)
    if(c->linear[0] > 0 || c->linear[0] < -.090001 || c->angular[2]!=0)return CONTROL_REJECT_LIMIT;
#endif
    return CONTROL_REJECT_NONE;
}
// 速度有来源世代和过期时间；通过控制门的输入才会进入底板发送流程。
bool ControlGate_Command(ControlGate *g,const ControlView *v,const ControlCommand *c){
    if(g->state!=CONTROL_STOPPING && g->state!=CONTROL_DISARMED &&
       c->received_ms>g->arm_local_ms)g->trace_rx_ms=c->received_ms;
    safety(g,v);
    if((g->state!=CONTROL_WAIT_INPUT && g->state!=CONTROL_ACTIVE) || !g->seen_armed)return false;
    ControlRejectDetail detail=reject_detail(g,v,c);
    if(detail!=CONTROL_REJECT_NONE){
        ++g->rejected;g->reject_detail=detail;
        g->reject_stamp_age_us=(int64_t)(v->epoch_ns/1000)-(int64_t)(c->stamp_ns/1000);
        g->reject_rx_age_ms=(int64_t)v->now_ms-(int64_t)c->received_ms;
        ControlGate_Stop(g,CONTROL_BAD_INPUT,v->now_ms);return false;
    }
#ifdef ROBOT_GUARDED_MOTION
    if(g->axis==AXIS_NONE){
        if(c->linear[0]>0){
            if(!v->front_ready){ControlGate_Stop(g,CONTROL_FRONT_LIDAR,v->now_ms);return false;}
            g->axis=AXIS_FORWARD;g->direction_revision=v->front_revision;
        }else if(c->angular[2]>0){
            if(!v->turn_ready){ControlGate_Stop(g,CONTROL_TURN_LIDAR,v->now_ms);return false;}
            g->axis=AXIS_LEFT;g->direction_revision=v->turn_revision;
        }else if(c->linear[0]<0){g->axis=AXIS_REVERSE;}
    }else if((g->axis==AXIS_FORWARD || g->axis==AXIS_LEFT) && c->linear[0]==0 && c->angular[2]==0){
        g->axis_finished=true;
    }
#endif
    const uint64_t age=v->epoch_ns-c->stamp_ns;
    uint32_t remaining=300u-(uint32_t)((age+999999ULL)/1000000ULL);
#ifdef ROBOT_REAR_TRIAL
#ifdef ROBOT_GUARDED_MOTION
    if((c->linear[0]!=0 || c->angular[2]!=0) && !g->rear_end_ms){
        /* Dedicated long-forward test image. Other axes keep their original hard deadline. */
        g->rear_end_ms=v->now_ms+(g->axis==AXIS_FORWARD ? 3250u : 1350u);
    }
#else
    if(c->linear[0]<0 && !g->rear_end_ms)g->rear_end_ms=v->now_ms+1350;
#endif
    if(g->rear_end_ms && g->rear_end_ms-v->now_ms<remaining)remaining=(uint32_t)(g->rear_end_ms-v->now_ms);
#endif
    g->expires_ms=v->now_ms+remaining;
    // 由最近的底板采样时间估计当前 STM32 时钟，再加命令剩余寿命。不能把 ROS 时间戳直接当底板截止时间。
    g->deadline=v->motion_tick+(uint32_t)(v->now_ms-v->motion_local_ms)+remaining;
    g->v_mm_s=(int16_t)lround(c->linear[0]*1000.0);
    g->w_mrad_s=(int16_t)lround(c->angular[2]*1000.0);
    g->trace_accept_ms=v->now_ms;
    g->last_stamp_ns=c->stamp_ns;g->state=CONTROL_ACTIVE;++g->accepted;
    return true;
}
// 请求与应答关联后才推进状态：先确认底板会话，再确认 ARM；拒绝或等不到 ACK 时停止本次控制。
void ControlGate_Ack(ControlGate *g,uint8_t command,uint8_t result,uint64_t now){
    if(!g->waiting || command!=g->pending_command)return;
    if(now-g->pending_ms>=100){++g->ack_timeouts;ControlGate_Stop(g,CONTROL_ACK_TIMEOUT,now);return;}
    g->waiting=false;
    if(result!=REPLY_OK){
        ++g->ack_rejections;g->last_ack_reject_command=command;g->last_ack_reject_result=result;
        ControlGate_Stop(g,CONTROL_ACK_REJECTED,now);return;
    }
    if(command==CMD_GATEWAY_VELOCITY)g->trace_velocity_ack_ms=now;
    if(g->state==CONTROL_SESSION)g->state=CONTROL_ARM;
    else if(g->state==CONTROL_ARM){g->state=CONTROL_WAIT_INPUT;g->arm_ack_ms=now;}
}
// 状态机生成底板帧：会话 0x0A、使能 0x03、速度 0x09；停车路径先送零速，再撤销使能。
size_t ControlGate_Tick(ControlGate *g,const ControlView *v,uint8_t *out,size_t capacity){
    safety(g,v);
    uint8_t p[14]={0},command=0,length=0;
    if(g->state==CONTROL_STOPPING){
        // 停车不能只凭发过 STOP；要收到晚于停车请求的新底板状态，确认已撤销使能且输出为零。
        if(g->stop_stage>=2 && v->uart_connected && fresh(v->now_ms,v->status_local_ms) &&
           v->status_local_ms>g->stop_ms && outputs_zero(v)){g->state=CONTROL_DISARMED;return 0;}
        if(g->stop_stage>=2 && v->now_ms<g->next_tx_ms)return 0;
        if(g->stop_stage==0){command=CMD_VELOCITY;length=4;}
        else{command=CMD_PERIPHERAL;length=2;p[0]=1;p[1]=0;}
        size_t n=RobotFrame_Encode(command,p,length,out,capacity);
        if(n){if(g->stop_stage<2)++g->stop_stage;g->next_tx_ms=v->now_ms+50;}
        return n;
    }
    if(g->waiting)return 0;
    if(g->state==CONTROL_SESSION){command=CMD_GATEWAY_SESSION;length=4;Robot_PutU32(p,g->session);}
    else if(g->state==CONTROL_ARM){command=CMD_PERIPHERAL;length=2;p[0]=1;p[1]=1;}
    else if(g->state==CONTROL_ACTIVE && g->last_stamp_ns!=g->last_tx_stamp_ns && v->now_ms>=g->next_tx_ms){
        /* safety() handles actual expiry. Keep the deadline and next TX slot so a fresh input can resume immediately. */
        if(g->expires_ms-v->now_ms<=VELOCITY_TX_MIN_REMAINING_MS)return 0;
        command=CMD_GATEWAY_VELOCITY;length=14;Robot_PutU32(p,g->session);Robot_PutU16(p+4,g->sequence);
        Robot_PutU32(p+6,g->deadline);Robot_PutU16(p+10,(uint16_t)g->v_mm_s);Robot_PutU16(p+12,(uint16_t)g->w_mrad_s);
    }else return 0;
    size_t n=RobotFrame_Encode(command,p,length,out,capacity);
    if(n){g->waiting=true;g->pending_command=command;g->pending_ms=v->now_ms;
        if(command==CMD_GATEWAY_VELOCITY){
            /* Once accepted, STM32 holds the command until its absolute deadline. */
            g->last_tx_stamp_ns=g->last_stamp_ns;++g->sequence;++g->velocity_tx;g->next_tx_ms=v->now_ms+50;
        }
    }
    return n;
}
const char *ControlGate_StateName(ControlState s){
    static const char *const names[]={"STOPPING","DISARMED","SESSION","ARM","WAIT_INPUT","ACTIVE"};
    return (unsigned)s<sizeof(names)/sizeof(*names)?names[s]:"UNKNOWN";
}
const char *ControlGate_ReasonName(ControlReason r){
    static const char *const names[]={"BOOT","LOCAL_STOP","LINK_LOST","FEEDBACK_STALE","RESET","BOARD_FAULT",
        "ACK_TIMEOUT","ACK_REJECTED","BAD_INPUT","INPUT_EXPIRED","BOARD_DISARMED","TRANSPORT","REAR_LIDAR","REAR_TIME_LIMIT","FRONT_LIDAR","TURN_LIDAR",
        "ROS_OFFLINE","EPOCH_INVALID","EPOCH_SHIFT","ROS_PROGRESS_TIMEOUT","WIFI_OFFLINE"};
    return (unsigned)r<sizeof(names)/sizeof(*names)?names[r]:"UNKNOWN";
}
const char *ControlGate_RejectName(ControlRejectDetail detail){
    static const char *const names[]={"NONE","FRAME","PRE_ARM","RX_AFTER_POLL","REPLAY","FUTURE_STAMP",
        "STALE_STAMP","NONFINITE","AXES","LIMIT"};
    return (unsigned)detail<sizeof(names)/sizeof(*names)?names[detail]:"UNKNOWN";
}

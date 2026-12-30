#include "ros_messages.h"
#include "control_bridge.h"
#include "robot_protocol.h"
#include <rosidl_runtime_c/string_functions.h>
#include <diagnostic_msgs/msg/detail/diagnostic_status__functions.h>
#include <diagnostic_msgs/msg/detail/key_value__functions.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static void stamp(builtin_interfaces__msg__Time *t,uint64_t ns){t->sec=(int32_t)(ns/1000000000);t->nanosec=(uint32_t)(ns%1000000000);}
static const char *keys[]={"arm","faults","command_timeout","imu_flags","imu_fallback","uart_link","epoch_synced","status_age_ms","imu_age_ms","clock_resets","parser_errors","esp_uart_errors","transport_errors","ack_errors","stm32_uart_errors","rx_overflow","bad_checksum","tx_drops","timing_overruns","covariance_measured","wheel_trace_v1"};
bool RosMessages_Init(RosMessages *m){
 memset(m,0,sizeof(*m));
 if(!nav_msgs__msg__Odometry__init(&m->odom)||!sensor_msgs__msg__Imu__init(&m->imu)||!sensor_msgs__msg__BatteryState__init(&m->battery)||!diagnostic_msgs__msg__DiagnosticArray__init(&m->diagnostics))return false;
 if(!rosidl_runtime_c__String__assign(&m->odom.header.frame_id,"odom")||!rosidl_runtime_c__String__assign(&m->odom.child_frame_id,"base_link")||!rosidl_runtime_c__String__assign(&m->imu.header.frame_id,"imu_link")||!rosidl_runtime_c__String__assign(&m->battery.header.frame_id,"base_link"))return false;
 // Provisional conservative variances, not measured accuracy; planar unobserved axes stay large.
 const double pose[6]={0.0025,0.0025,1e6,1e6,1e6,0.01};
 const double twist[6]={0.0025,1e6,1e6,1e6,1e6,0.01};
 for(int k=0;k<6;k++){m->odom.pose.covariance[k*7]=pose[k];m->odom.twist.covariance[k*7]=twist[k];}
 m->imu.orientation.w=1;m->imu.orientation_covariance[0]=-1;
 // ROS Imu specifies all-zero acceleration/gyro covariance as unknown.
 m->battery.temperature=m->battery.current=m->battery.charge=m->battery.capacity=m->battery.design_capacity=m->battery.percentage=NAN;
 m->battery.power_supply_status=0;m->battery.power_supply_health=0;m->battery.power_supply_technology=0;
 if(!diagnostic_msgs__msg__DiagnosticStatus__Sequence__init(&m->diagnostics.status,1))return false;
 diagnostic_msgs__msg__DiagnosticStatus *d=m->diagnostics.status.data;
 if(!rosidl_runtime_c__String__assign(&d->name,"robot_base/telemetry")||!rosidl_runtime_c__String__assign(&d->hardware_id,"stm32f103_esp32s3")||!rosidl_runtime_c__String__assign(&d->message,"                                                                ")||!diagnostic_msgs__msg__KeyValue__Sequence__init(&d->values,sizeof(keys)/sizeof(keys[0])))return false;
 for(size_t k=0;k<d->values.size;k++){
  char trace_reserve[WHEEL_TRACE_TEXT_CAP];
  const bool wheel=k+1==d->values.size;
  if(wheel){memset(trace_reserve,'0',sizeof(trace_reserve)-1);trace_reserve[sizeof(trace_reserve)-1]='\0';}
  if(!rosidl_runtime_c__String__assign(&d->values.data[k].key,keys[k])||!rosidl_runtime_c__String__assign(&d->values.data[k].value,wheel?trace_reserve:"00000000000000000000"))return false;
 }
 return true;
}
void RosMessages_Fini(RosMessages *m){nav_msgs__msg__Odometry__fini(&m->odom);sensor_msgs__msg__Imu__fini(&m->imu);sensor_msgs__msg__BatteryState__fini(&m->battery);diagnostic_msgs__msg__DiagnosticArray__fini(&m->diagnostics);memset(m,0,sizeof(*m));}
void RosMessages_Odom(RosMessages *m,const TelemetryOdom *o){
 stamp(&m->odom.header.stamp,o->stamp_ns);m->odom.pose.pose.position.x=o->x;m->odom.pose.pose.position.y=o->y;m->odom.pose.pose.orientation.z=o->qz;m->odom.pose.pose.orientation.w=o->qw;m->odom.twist.twist.linear.x=o->v;m->odom.twist.twist.angular.z=o->w;
}
void RosMessages_Imu(RosMessages *m,const TelemetryImu *i){
 stamp(&m->imu.header.stamp,i->stamp_ns);m->imu.linear_acceleration.x=i->accel[0];m->imu.linear_acceleration.y=i->accel[1];m->imu.linear_acceleration.z=i->accel[2];m->imu.angular_velocity.x=i->gyro[0];m->imu.angular_velocity.y=i->gyro[1];m->imu.angular_velocity.z=i->gyro[2];
}
void RosMessages_Battery(RosMessages *m,const TelemetryBattery *b){stamp(&m->battery.header.stamp,b->stamp_ns);m->battery.voltage=(float)b->voltage;m->battery.present=isfinite(b->voltage);}
void RosMessages_Diagnostics(RosMessages *m,const TelemetrySnapshot *s,uint64_t now,int64_t epoch,bool synced){
 const Telemetry *t=&s->telemetry;const uint8_t *p=t->status.data;uint16_t flags=Robot_GetU16(p+4),faults=Robot_GetU16(p+6),imu_flags=Robot_GetU16(t->imu.data+4);
 bool fresh=s->connected&&t->status.have&&now>=t->status.sample_us&&now-t->status.sample_us<=500000;
 bool imu_fresh=t->imu.have&&now>=t->imu.sample_us&&now-t->imu.sample_us<=100000&&(imu_flags&7)==7&&!(imu_flags&8)&&Robot_GetU16(t->imu.data+38)<=100;
 bool fallback=(imu_flags&16)&&!(imu_flags&32);
 diagnostic_msgs__msg__DiagnosticStatus *d=m->diagnostics.status.data;
 d->level=!fresh?3:faults?2:(!synced||!imu_fresh||fallback||(flags&32)||s->parser_errors||s->uart_errors||s->transport_errors||s->ack_errors)?1:0;
 const char *message=d->level==3?"UART telemetry stale":d->level==2?"STM32 fault latched":d->level==1?"telemetry warning":"read-only telemetry OK";
 // This buffer was allocated once during init; selected text fits its capacity.
 int text_length=snprintf(d->message.data,d->message.capacity,"%s",message);
 d->message.size=text_length>0?(size_t)text_length:0;
 stamp(&m->diagnostics.header.stamp,synced?(uint64_t)epoch+now*1000:0);
 int64_t values[]={!!(flags&2),faults,!!(flags&8),imu_flags,fallback,s->connected,synced,
  t->status.have&&now>=t->status.sample_us?(int64_t)((now-t->status.sample_us)/1000):-1,t->imu.have&&now>=t->imu.sample_us?(int64_t)((now-t->imu.sample_us)/1000):-1,
  t->resets,s->parser_errors,s->uart_errors,s->transport_errors,s->ack_errors,Robot_GetU16(p+52),Robot_GetU16(p+50),Robot_GetU16(p+54),Robot_GetU16(p+56),Robot_GetU16(p+58),0};
 for(size_t k=0;k<sizeof(values)/sizeof(values[0]);k++){rosidl_runtime_c__String *v=&d->values.data[k].value;int z=snprintf(v->data,v->capacity,"%" PRId64,values[k]);v->size=z>0?(size_t)z:0;}
 RosMessages_Wheels(m,NULL,now,0);
}
void RosMessages_Wheels(RosMessages *m,const WheelTrace *w,uint64_t now,int64_t epoch){
 diagnostic_msgs__msg__DiagnosticStatus *d=m->diagnostics.status.data;
 rosidl_runtime_c__String *v=&d->values.data[d->values.size-1].value;
 v->data[0]='\0';v->size=w?WheelTrace_Encode(w,now,epoch,v->data,v->capacity):0u;
}

static int32_t age_ms(uint64_t at,uint64_t stamp){
 return stamp && stamp<=at && at-stamp<=INT32_MAX?(int32_t)(at-stamp):-1;
}
/* Borrowed strings and the array live until synchronous rcl_publish returns. */
static rosidl_runtime_c__String stop_text(const char *text){
 size_t n=strlen(text);return (rosidl_runtime_c__String){.data=(char *)text,.size=n,.capacity=n+1};
}
uint32_t RosMessages_StopDiagnostic(RosStopDiagnostic *out,const RosMessages *m,ControlStopTrace s,uint64_t now_us,int64_t epoch_offset_ns){
 const uint64_t now_ms=now_us/1000;
 if(!s.revision || s.stop_ms>now_ms)return 0;
 int n=snprintf(out->text,sizeof(out->text),"%" PRIu32 ",%" PRIu64 ",%" PRId32 ",%u,%u,%" PRId32 ",%" PRId32 ",%" PRId32 ",%u",
  s.revision,s.stop_ms,age_ms(now_ms,s.stop_ms),(unsigned)s.reason,(unsigned)s.phase,
  age_ms(s.stop_ms,s.rx_ms),age_ms(s.stop_ms,s.accept_ms),age_ms(s.stop_ms,s.velocity_ack_ms),(unsigned)s.reject);
 if(n<=0 || (size_t)n>=sizeof(out->text))return 0;
 out->values[0]=(diagnostic_msgs__msg__KeyValue){stop_text("drive_stop_v1"),stop_text(out->text)};
 out->values[1]=(diagnostic_msgs__msg__KeyValue){stop_text("epoch_synced"),stop_text("1")};
 out->status=(diagnostic_msgs__msg__DiagnosticStatus){.level=0,.name=stop_text("robot_base/drive_stop"),
  .message=stop_text("recorded drive stop"),.hardware_id=stop_text("stm32f103_esp32s3"),.values={out->values,2,2}};
 out->message=(diagnostic_msgs__msg__DiagnosticArray){.header=m->diagnostics.header,.status={&out->status,1,1}};
 stamp(&out->message.header.stamp,(uint64_t)((int64_t)now_ms*1000000+epoch_offset_ns));
 return s.revision;
}

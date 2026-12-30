#include "telemetry.h"
#include "robot_protocol.h"
#include <math.h>
#include <string.h>
static uint32_t u32(const uint8_t *p){return (uint32_t)Robot_GetI32(p);}
static int64_t delta(uint32_t a,uint32_t b){uint32_t d=a-b;return d<0x80000000u?(int64_t)d:(int64_t)d-4294967296LL;}
// 底板时间轴不再可信时，旧遥测整体失效，并递增世代让发布端重新接续。
static void invalidate(Telemetry *t){
 t->clock_valid=false;t->status.have=t->motion.have=t->imu.have=false;++t->generation;++t->resets;
}
void Telemetry_Init(Telemetry *t){memset(t,0,sizeof(*t));}
// 同时记住底板样本和 ESP32 收包时刻，为后面的时钟换算及去重提供依据。
static void save(Telemetry *t,TelemetrySample *s,const uint8_t *p,size_t n,uint64_t us){
 uint32_t raw=u32(p);
 if(s->have&&delta(raw,s->raw_ms)<=0){++t->duplicates;return;}
 int64_t relative=delta(raw,t->clock_raw);
 if(relative>100||relative < -500)return;
 int64_t local=(int64_t)t->anchor_local_us+((int64_t)t->clock_extended_ms+relative-(int64_t)t->anchor_extended_ms)*1000;
 if(local<0||local>(int64_t)us+10000)return;
 memcpy(s->data,p,n);s->raw_ms=raw;s->sample_us=(uint64_t)local;s->received_us=us;s->have=true;++s->sequence;
}
// 按包号和载荷长度分发底板运动、IMU 和状态数据；各类样本不会混用。
void Telemetry_Frame(Telemetry *t,uint8_t command,const uint8_t *p,size_t length,uint64_t us){
 size_t expected=command==MSG_STATUS?60:command==MSG_MOTION?24:command==MSG_IMU?40:command==MSG_INFO?36:0;
 if(!expected)return;
 if(length!=expected){++t->malformed;return;}
 if(command==MSG_INFO){
  if(t->have_info&&memcmp(t->info,p,32)!=0)invalidate(t);
  memcpy(t->info,p,32);t->have_info=true;return;
 }
 if(command==MSG_STATUS){
  uint32_t raw=u32(p);
  if(t->clock_valid){
   int64_t d=delta(raw,t->clock_raw);
   if(d==0){++t->duplicates;return;}
   uint64_t elapsed=us-t->last_status_us;
   if(d<0||elapsed>1000000||d*1000>(int64_t)elapsed+500000)invalidate(t);
   else {
    uint64_t projected=t->anchor_local_us+(t->clock_extended_ms+(uint64_t)d-t->anchor_extended_ms)*1000;
    uint64_t residual=us>projected?us-projected:projected-us;
    if(residual>200000)invalidate(t);
    else t->clock_extended_ms+=(uint64_t)d;
   }
  }
  if(!t->clock_valid){
   t->clock_extended_ms=raw;t->anchor_extended_ms=raw;t->anchor_local_us=us;t->clock_valid=true;
  }else{
   uint64_t projected=t->anchor_local_us+(t->clock_extended_ms-t->anchor_extended_ms)*1000;
   if(us<projected)t->anchor_local_us-=projected-us;
  }
  t->clock_raw=raw;t->last_status_us=us;
 }
 if(!t->clock_valid)return;
 TelemetrySample *s=command==MSG_STATUS?&t->status:command==MSG_MOTION?&t->motion:&t->imu;
 save(t,s,p,length,us);
}
void Telemetry_Begin(const Telemetry *t,TelemetryCursor *c,uint64_t now){
 memset(c,0,sizeof(*c));c->sequence[0]=t->motion.sequence;c->sequence[1]=t->imu.sequence;c->sequence[2]=t->status.sequence;c->cutoff_us=now;
}
// 只转发时间有效且尚未发布的新样本，防止缓存遥测在重连后以新数据的身份被导航使用。
static bool stamp(const Telemetry *t,TelemetryCursor *c,const TelemetrySample *s,unsigned k,uint64_t now,uint64_t max_age,int64_t epoch,uint64_t *out){
 if(!t->clock_valid||!s->have||epoch<=0||s->sequence==c->sequence[k]||s->received_us<=c->cutoff_us||s->sample_us<=c->cutoff_us||now<s->received_us||now<s->sample_us||now-s->received_us>max_age||now-s->sample_us>max_age)return false;
 uint64_t value=(uint64_t)epoch+s->sample_us*1000;
 if(value<=c->stamp_ns[k])return false;
 c->stamp_ns[k]=value;c->sequence[k]=s->sequence;*out=value;return true;
}
// 从底板 0x84 取控制采样位姿和速度，把毫米、毫弧度换为 ROS 的米、弧度。
bool Telemetry_Odom(const Telemetry *t,TelemetryCursor *c,uint64_t now,int64_t epoch,TelemetryOdom *o){
 if(!stamp(t,c,&t->motion,0,now,200000,epoch,&o->stamp_ns))return false;
 const uint8_t *p=t->motion.data;double yaw=Robot_GetI32(p+12)/1000.0;
 o->x=Robot_GetI32(p+4)/1000.0;o->y=Robot_GetI32(p+8)/1000.0;o->qz=sin(yaw/2);o->qw=cos(yaw/2);o->v=Robot_GetI16(p+16)/1000.0;o->w=Robot_GetI16(p+18)/1000.0;return true;
}
// 只转发已校准、状态有效且时间未过期的 IMU 样本，再将加速度和角速度换成 ROS 所用的单位。
bool Telemetry_Imu(const Telemetry *t,TelemetryCursor *c,uint64_t now,int64_t epoch,TelemetryImu *o){
 const uint8_t *p=t->imu.data;
 if((Robot_GetU16(p+4)&7)!=7||(Robot_GetU16(p+4)&8)||Robot_GetU16(p+38)>100||
    (p[6]!=0x68&&p[6]!=0x70)||(p[7]!=0x68&&p[7]!=0x69))return false;
 if(!stamp(t,c,&t->imu,1,now,100000,epoch,&o->stamp_ns))return false;
 for(int k=0;k<3;k++){o->accel[k]=Robot_GetI16(p+8+2*k)*0.00980665;o->gyro[k]=Robot_GetI16(p+14+2*k)/1000.0;}return true;
}
// 电池遥测来自底板状态帧；无效读数保留为未知，不能把它误显示为 0 V。
bool Telemetry_Battery(const Telemetry *t,TelemetryCursor *c,uint64_t now,int64_t epoch,TelemetryBattery *o){
 if(!stamp(t,c,&t->status,2,now,500000,epoch,&o->stamp_ns))return false;
 uint16_t mv=Robot_GetU16(t->status.data+36);o->voltage=(Robot_GetU16(t->status.data+4)&16)&&mv!=0xffff?mv/1000.0:NAN;return true;
}

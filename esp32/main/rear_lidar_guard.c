#include "rear_lidar_guard.h"
#include <math.h>
#include <string.h>

/* Mounted at the axle center, with laser zero toward the tail. Millimeters. */
enum { SCAN_TIMEOUT_MS=250, MIN_SAMPLES=200, MAX_SAMPLES=650,
       REAR_LIMIT_MM=120, REAR_HALF_WIDTH_MM=120, REAR_CORNER_RANGE_CEIL_MM=170 };
static unsigned u16(const uint8_t *p){return p[0]|((unsigned)p[1]<<8);}
#ifdef ROBOT_GUARDED_MOTION
enum { FRONT_LIMIT_MM=250, FRONT_HALF_WIDTH_MM=120, FRONT_RANGE_CEIL_MM=278,
       TURN_LIMIT_MM=140, DIR_MIN_SWEEP_MS=50, DIR_SECTOR_HITS=2 };
// 撤销已确认畅通的状态时递增版本；连续丢失期间不会在每个样本上重复递增。
static void invalidate_dir(DirectionLidarGuard *d){if(d->clear_sweeps>=3)++d->revision;d->clear_sweeps=0;}
static void obstacle_dir(DirectionLidarGuard *d){invalidate_dir(d);d->sweep_obstacle=true;d->obstacle=true;}
static RearLidarView dir_read(const DirectionLidarGuard *d,uint64_t now){
    return (RearLidarView){.revision=d->revision,.valid_until_ms=d->good_ms+SCAN_TIMEOUT_MS,
        .ready=d->clear_sweeps>=3 && now>=d->good_ms && now-d->good_ms<SCAN_TIMEOUT_MS,.obstacle=d->obstacle};
}
RearLidarView RearLidar_FrontRead(const RearLidarGuard *g,uint64_t now){return dir_read(&g->front,now);}
RearLidarView RearLidar_TurnRead(const RearLidarGuard *g,uint64_t now){return dir_read(&g->turn,now);}
static void finish_dir(DirectionLidarGuard *d,bool covered,uint64_t now){
    if(covered && !d->sweep_obstacle){if(d->clear_sweeps<3)++d->clear_sweeps;d->obstacle=false;d->good_ms=now;}
    else invalidate_dir(d);
    d->sweep_obstacle=false;
}
static void directional_sample(RearLidarGuard *g,float angle,unsigned d){
    if(angle<0)angle+=360;
    if(angle>=360)angle-=360;
    if(angle<0 || angle>=360)return;
    if(d>=100){unsigned bin=(unsigned)(angle/15.0f);if(bin<24 && g->directional_hits[bin]<DIR_SECTOR_HITS)++g->directional_hits[bin];}
    if(d<=TURN_LIMIT_MM)obstacle_dir(&g->turn);
    if(d<=FRONT_RANGE_CEIL_MM && angle>=90 && angle<=270){
        const float rad=angle*0.01745329252f;
        if(-(float)d*cosf(rad)<=FRONT_LIMIT_MM && fabsf(d*sinf(rad))<=FRONT_HALF_WIDTH_MM)
            obstacle_dir(&g->front);
    }
}
#endif
static void invalidate(RearLidarGuard *g){if(g->clear_sweeps>=3)++g->revision;g->clear_sweeps=0;}
static void invalidate_parser(RearLidarGuard *g){
    invalidate(g);
#ifdef ROBOT_GUARDED_MOTION
    invalidate_dir(&g->front);invalidate_dir(&g->turn);
#endif
    g->in_sweep=false;
}
// UART 数据不连续时清除解析状态和积累的覆盖证据，不能把断点两边拼成整圈。
void RearLidar_Fault(RearLidarGuard *g){invalidate_parser(g);g->used=0;}
RearLidarView RearLidar_Read(const RearLidarGuard *g,uint64_t now){
    return (RearLidarView){.revision=g->revision,.valid_until_ms=g->good_ms+SCAN_TIMEOUT_MS,
        .ready=g->clear_sweeps>=3 && now>=g->good_ms && now-g->good_ms<SCAN_TIMEOUT_MS,.obstacle=g->obstacle};
}
static void sample(RearLidarGuard *g,float a,unsigned d){
#ifdef ROBOT_GUARDED_MOTION
    /* A near return below the rated range is not used as clear coverage. */
    if(d>0 && d<100)directional_sample(g,a,d);
#endif
    if(d<100 || d>8000)return;
    if(a>=360)a-=360;
    /* Match the angle correction in the already exercised Windows decoder. */
    float angle=a-atanf(19.16f*((float)d-90.15f)/(90.15f*d))*57.2957795f;
#ifdef ROBOT_GUARDED_MOTION
    directional_sample(g,angle,d);
#endif
    if(angle>=180)angle-=360;
    if(angle>-90 && angle<90 && d<=REAR_CORNER_RANGE_CEIL_MM){
        float rad=angle*0.01745329252f;
        if(d*cosf(rad)<=REAR_LIMIT_MM && fabsf(d*sinf(rad))<=REAR_HALF_WIDTH_MM){
            invalidate(g);g->sweep_obstacle=true;g->obstacle=true;
        }
    }
    if(angle>=-45 && angle<45){unsigned i=(unsigned)((angle+45)/18);if(i<5 && g->hits[i]<2)++g->hits[i];}
}
static void frame(RearLidarGuard *g,unsigned ct,unsigned f,unsigned l,uint64_t now,size_t trailing){
    unsigned n=ct>>8;
#ifndef ROBOT_GUARDED_MOTION
    (void)trailing;
#endif
    if(ct&1u){
#ifdef ROBOT_GUARDED_MOTION
        /* A UART read can contain two markers; the read time is not their shared timestamp.
         * Backdate by 8N1 serialization time for the bytes after the marker. */
        const uint64_t back_ms=((uint64_t)trailing*10000u+115199u)/115200u;
        const uint64_t marker_ms=now>back_ms?now-back_ms:0;
        bool valid=g->in_sweep && g->samples>=MIN_SAMPLES && g->samples<=MAX_SAMPLES &&
            marker_ms>=g->sweep_start_ms && marker_ms-g->sweep_start_ms>=DIR_MIN_SWEEP_MS &&
            marker_ms-g->sweep_start_ms<SCAN_TIMEOUT_MS;
        bool front=valid, turn=valid;
        for(unsigned i=0;i<24;i++){
            bool hit=g->directional_hits[i]>=DIR_SECTOR_HITS;
            turn=turn && hit;
            if(i>=6 && i<18)front=front && hit;
        }
        finish_dir(&g->front,front,marker_ms);finish_dir(&g->turn,turn,marker_ms);
        memset(g->directional_hits,0,sizeof(g->directional_hits));g->sweep_start_ms=marker_ms;
#endif
        bool covered=g->in_sweep && !g->sweep_obstacle && g->samples>=MIN_SAMPLES && g->samples<=MAX_SAMPLES;
        for(unsigned i=0;i<5;i++)covered=covered && g->hits[i]>=2;
        if(covered){if(g->clear_sweeps<3)++g->clear_sweeps;g->obstacle=false;g->good_ms=now;}
        else invalidate(g);
        g->in_sweep=true;g->sweep_obstacle=false;g->samples=0;memset(g->hits,0,sizeof(g->hits));
    }
    /* Some valid start markers encode a full turn instead of zero. */
    unsigned start=(f>>1)%23040, span=((l>>1)+23040-start)%23040;
    for(unsigned i=0;i<n;i++)sample(g,(start+(n>1?span*(float)i/(n-1):0))/64.0f,u16(g->bytes+10+2*i)>>2);
    g->samples+=n;
}
static void consume(RearLidarGuard *g,unsigned n){g->used-=n;memmove(g->bytes,g->bytes+n,g->used);}
// 接收块不对应激光协议帧，保留尚未收齐的尾字节等待下次输入。
void RearLidar_Feed(RearLidarGuard *g,const uint8_t *data,size_t count,uint64_t now){
    if(g->clear_sweeps && (now<g->good_ms || now-g->good_ms>=SCAN_TIMEOUT_MS))RearLidar_Fault(g);
#ifdef ROBOT_GUARDED_MOTION
    if(g->front.clear_sweeps && (now<g->front.good_ms || now-g->front.good_ms>=SCAN_TIMEOUT_MS))invalidate_dir(&g->front);
    if(g->turn.clear_sweeps && (now<g->turn.good_ms || now-g->turn.good_ms>=SCAN_TIMEOUT_MS))invalidate_dir(&g->turn);
#endif
    for(size_t i=0;i<count;i++){
        g->bytes[g->used++]=data[i];
        for(;;){
            if(!g->used)break;
            if(g->bytes[0]!=0xaa || (g->used>=2 && g->bytes[1]!=0x55)){
                invalidate_parser(g);consume(g,1);continue;
            }
            if(g->used<10)break;
            const unsigned ct=u16(g->bytes+2),f=u16(g->bytes+4),l=u16(g->bytes+6),n=ct>>8;
            if(n<1 || n>25 || ((ct&1u) && n!=1) || !(f&1u) || !(l&1u) || f>46081 || l>46081){
                invalidate_parser(g);consume(g,1);continue;
            }
            const unsigned length=10+2*n;if(g->used<length)break;
            unsigned check=0x55aa^ct^f^l;
            for(unsigned j=0;j<n;j++)check^=u16(g->bytes+10+2*j);
            if(check!=u16(g->bytes+8)){invalidate_parser(g);consume(g,1);continue;}
            frame(g,ct,f,l,now,count-i-1);consume(g,length);
        }
    }
}

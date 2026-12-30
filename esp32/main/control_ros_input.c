#include "control_ros_input.h"
#include <string.h>
#include <rosidl_runtime_c/string_functions.h>
bool ControlRos_InitMessage(geometry_msgs__msg__TwistStamped *m){
    if(!geometry_msgs__msg__TwistStamped__init(m))return false;
    /* microXRCE deserialization uses capacity; it does not grow this string. */
    if(!rosidl_runtime_c__String__assign(&m->header.frame_id,"base_link")){
        geometry_msgs__msg__TwistStamped__fini(m);return false;
    }
    return true;
}
// 保留 ROS 源时间戳和 ESP32 收到命令的本地时刻。控制门用这些时间判定迟到、重复或过期输入。
void ControlRos_Decode(const geometry_msgs__msg__TwistStamped *m,uint64_t ms,ControlCommand *out){
    memset(out,0,sizeof(*out));out->received_ms=ms;
    if(!m)return;
    out->linear[0]=m->twist.linear.x;out->linear[1]=m->twist.linear.y;out->linear[2]=m->twist.linear.z;
    out->angular[0]=m->twist.angular.x;out->angular[1]=m->twist.angular.y;out->angular[2]=m->twist.angular.z;
    bool stamp=m->header.stamp.sec>0 && m->header.stamp.nanosec<1000000000u;
    if(stamp)out->stamp_ns=(uint64_t)m->header.stamp.sec*1000000000ULL+m->header.stamp.nanosec;
    out->base_link=stamp && m->header.frame_id.data && m->header.frame_id.size==9 &&
        !memcmp(m->header.frame_id.data,"base_link",9);
}

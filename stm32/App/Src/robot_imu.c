#include "robot_imu.h"
#include "robot_config.h"
#include <math.h>
#include <string.h>
#define PI_F 3.14159265358979323846f
static int16_t be16(const uint8_t *p)
{ uint16_t v=(uint16_t)((uint16_t)p[0]<<8)|p[1]; return v<32768U ? (int16_t)v : (int16_t)((int32_t)v-65536); }
static void calibration_reset(RobotIMU *s)
{ s->samples=0;memset(s->sum,0,sizeof(s->sum));memset(s->sum_sq,0,sizeof(s->sum_sq)); }
void RobotIMU_Init(RobotIMU *s) {memset(s,0,sizeof(*s));}
void RobotIMU_Recalibrate(RobotIMU *s)
{ s->calibrated=0;s->attitude_ready=0;s->yaw=0;calibration_reset(s);memset(s->bias,0,sizeof(s->bias)); }
// 用样本时间和状态检查数据是否可用，不能把上一次成功的样本无限期用于估计。
int RobotIMU_Fresh(const RobotIMU *s,uint32_t now)
{ return s->valid && (uint32_t)(now-s->sample_ms)<=ROBOT_IMU_STALE_MS; }
// 先解码 MPU 大端寄存器并映射到车体坐标，再换算为 m/s² 和 rad/s；这与 UART 的小端格式不同。
void RobotIMU_Update(RobotIMU *s,const uint8_t raw[14],uint8_t who,uint32_t now,int stationary)
{
  const int axes[3]={ROBOT_IMU_AXIS_X,ROBOT_IMU_AXIS_Y,ROBOT_IMU_AXIS_Z};
  int a[3];
  for(unsigned i=0;i<3;++i) {a[i]=axes[i]<0 ? -axes[i] : axes[i];if(a[i]<1 || a[i]>3) {s->valid=0;return;}}
  /* Only proper rotations: a reflected frame reverses angular velocity. */
  int permutation=((a[0]-a[1])*(a[1]-a[2])*(a[0]-a[2]))<0 ? 1:-1;
  if(a[0]==a[1] || a[0]==a[2] || a[1]==a[2] ||
     permutation*(axes[0]<0?-1:1)*(axes[1]<0?-1:1)*(axes[2]<0?-1:1)!=1) {s->valid=0;return;}
  uint32_t elapsed=now-s->sample_ms;
  int continuous=s->valid && elapsed>=5U && elapsed<=30U;
  float uncorrected[3];
  for(unsigned i=0;i<3;++i) {
    float sign=axes[i]<0 ? -1.0f:1.0f;
    s->accel[i]=sign*(float)be16(raw+2*(a[i]-1))*(9.80665f/16384.0f);
    uncorrected[i]=sign*(float)be16(raw+8+2*(a[i]-1))*(PI_F/(180.0f*65.5f));
  }
  s->temperature_c=(float)be16(raw+6)/(who==0x70 ? 333.87f:340.0f)+(who==0x70 ? 21.0f:36.53f);
  float norm=sqrtf(s->accel[0]*s->accel[0]+s->accel[1]*s->accel[1]+s->accel[2]*s->accel[2]);
  // 零偏需要连续静止样本；搬动车时重新累计。重力方向能修正横滚和俯仰，不能给出绝对航向。
  if(!s->calibrated) {
    /* Estimate gyro bias without assuming the accelerometer is calibrated.
     * Use the attitude correction's gravity plausibility band; stationary
     * wheels, gyro-rate and variance checks still reject motion. */
    int quiet=stationary && norm>8.8f && norm<10.8f;
    for(unsigned i=0;i<3;++i) if(fabsf(uncorrected[i])>0.10f) quiet=0;
    if(!continuous || !quiet) calibration_reset(s);
    if(quiet) {
      for(unsigned i=0;i<3;++i) {s->sum[i]+=uncorrected[i];s->sum_sq[i]+=uncorrected[i]*uncorrected[i];}
      ++s->samples;
      if(s->samples>=ROBOT_IMU_CALIBRATION_SAMPLES) {
        int stable=1;
        for(unsigned i=0;i<3;++i) {
          float mean=s->sum[i]/(float)s->samples;
          if(s->sum_sq[i]/(float)s->samples-mean*mean>0.000225f) stable=0;
        }
        if(stable) {
          for(unsigned i=0;i<3;++i) s->bias[i]=s->sum[i]/(float)s->samples;
          s->calibrated=1;s->yaw=0;s->attitude_ready=0;
        } else calibration_reset(s);
      }
    }
  }
  // 先减去静止标定得到的零偏，再用角速度积分，减小静止时姿态缓慢漂移。
  for(unsigned i=0;i<3;++i) s->gyro[i]=uncorrected[i]-(s->calibrated?s->bias[i]:0.0f);
  float ar=atan2f(s->accel[1],s->accel[2]);
  float ap=atan2f(-s->accel[0],hypotf(s->accel[1],s->accel[2]));
  if(!s->attitude_ready || !continuous) {s->roll=ar;s->pitch=ap;s->attitude_ready=1;}
  else {
    float dt=(float)elapsed*0.001f;
    /* Euler body-rate equations; suppress the singularity near +/-90deg. */
    float cr=cosf(s->roll),sr=sinf(s->roll),cp=cosf(s->pitch);
    float yaw_rate=fabsf(cp)>0.2f ? (s->gyro[1]*sr+s->gyro[2]*cr)/cp : s->gyro[2];
    float roll_rate=s->gyro[0]+yaw_rate*sinf(s->pitch);
    float pitch_rate=s->gyro[1]*cr-s->gyro[2]*sr;
    s->roll=remainderf(s->roll+roll_rate*dt,2*PI_F);
    s->pitch=remainderf(s->pitch+pitch_rate*dt,2*PI_F);
    // 仅在加速度模长接近重力时，用重力方向缓慢修正横滚和俯仰。
    if(norm>8.8f && norm<10.8f) {
      float gain=dt/(0.5f+dt);
      s->roll+=gain*remainderf(ar-s->roll,2*PI_F);
      s->pitch+=gain*remainderf(ap-s->pitch,2*PI_F);
    }
    if(s->calibrated) s->yaw=remainderf(s->yaw+yaw_rate*dt,2*PI_F);
  }
  s->sample_ms=now;s->valid=1;
}

#include "robot_imu.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static void word(uint8_t *p,int16_t v) {p[0]=(uint8_t)((uint16_t)v>>8);p[1]=(uint8_t)v;}
static void recorded_nose_up_is_negative_pitch(void)
{
  /* Two confirmed nose-up holds from the mounted board, rounded back from
   * telemetry to sensor LSB. Sensor +Y is forward; these must be pitch,
   * not roll, in the vehicle frame. */
  const int16_t sensor_accel[][3]={{-590,6177,16335},{-115,7569,15516}};
  for(unsigned hold=0;hold<sizeof(sensor_accel)/sizeof(sensor_accel[0]);++hold) {
    RobotIMU s;uint8_t p[14]={0};
    for(unsigned axis=0;axis<3;++axis) word(p+axis*2,sensor_accel[hold][axis]);
    RobotIMU_Init(&s);RobotIMU_Update(&s,p,0x68,10,0);
    assert(s.valid && s.pitch<-0.30f && s.pitch>-0.50f);
    assert(fabsf(s.roll)<0.05f);
    assert(s.accel[0]>3.5f && fabsf(s.accel[1])<0.4f);
  }
}
static void mounted_gyro_uses_vehicle_axes(void)
{
  RobotIMU s;uint8_t p[14]={0};word(p+4,16384);
  RobotIMU_Init(&s);
  for(unsigned i=1;i<=220;++i) RobotIMU_Update(&s,p,0x68,i*10,1);
  assert(s.calibrated);
  /* Sensor rates +10/+20/+30 deg/s become vehicle +20/-10/+30 deg/s. */
  word(p+8,655);word(p+10,1310);word(p+12,1965);
  RobotIMU_Update(&s,p,0x68,2210,0);
  assert(fabsf(s.gyro[0]-0.349066f)<0.001f);
  assert(fabsf(s.gyro[1]+0.174533f)<0.001f);
  assert(fabsf(s.gyro[2]-0.523599f)<0.001f);
}
static void stationary_accel_offset_calibration(void)
{
  /* Observed stationary board norm is about 10.40m/s^2. The opposite face
   * can read about 9.2m/s^2 with the same uncalibrated accelerometer offset. */
  const int16_t accel_z[]={17360,-15360};
  for(unsigned face=0;face<sizeof(accel_z)/sizeof(accel_z[0]);++face) {
    RobotIMU s;uint8_t p[14]={0};
    word(p,800);word(p+2,310);word(p+4,accel_z[face]);
    word(p+8,71);word(p+10,9);word(p+12,29);
    RobotIMU_Init(&s);
    for(unsigned i=1;i<200;++i) RobotIMU_Update(&s,p,0x68,i*10,1);
    assert(!s.calibrated && s.samples==199);
    RobotIMU_Update(&s,p,0x68,2000,0);
    assert(!s.calibrated && s.samples==0); /* movement still restarts the window */
    for(unsigned i=201;i<=400;++i) RobotIMU_Update(&s,p,0x68,i*10,1);
    assert(s.calibrated && s.samples==200 && s.valid);
    for(unsigned axis=0;axis<3;++axis) assert(fabsf(s.gyro[axis])<0.001f);
    /* Gyro calibration must not normalize or otherwise hide accel bias. */
    assert(fabsf(s.accel[2]-(float)accel_z[face]*(9.80665f/16384.0f))<0.001f);
  }
}
int main(void)
{
  recorded_nose_up_is_negative_pitch();
  mounted_gyro_uses_vehicle_axes();
  stationary_accel_offset_calibration();
  RobotIMU s; uint8_t p[14]={0}; word(p+4,16384);word(p+8,65);word(p+12,131);
  RobotIMU_Init(&s);
  for(unsigned i=1;i<=220;++i) RobotIMU_Update(&s,p,0x68,i*10,1);
  assert(s.calibrated && s.samples>=200 && s.valid);
  assert(fabsf(s.accel[2]-9.80665f)<0.001f && fabsf(s.gyro[2])<0.001f);
  assert(fabsf(s.temperature_c-36.53f)<0.01f && fabsf(s.roll)<0.001f);
  word(p+12,131+6550); /* +100deg/s in configured +/-500dps range */
  for(unsigned i=221;i<=320;++i) RobotIMU_Update(&s,p,0x68,i*10,0);
  assert(fabsf(s.gyro[2]-1.745329f)<0.001f);
  assert(fabsf(s.yaw-1.745329f)<0.02f);
  assert(!RobotIMU_Fresh(&s,3301));
  float previous=s.yaw; RobotIMU_Update(&s,p,0x68,4000,0);
  assert(fabsf(s.yaw-previous)<0.001f); /* no integration over a gap */
  RobotIMU_Recalibrate(&s);
  for(unsigned i=1;i<300;++i) RobotIMU_Update(&s,p,0x68,4000+i*10,1);
  assert(!s.calibrated); /* rotating cannot become the gyro bias */
  word(p+12,131);word(p,8000); /* acceleration excludes calibration */
  for(unsigned i=1;i<300;++i) RobotIMU_Update(&s,p,0x70,8000+i*10,1);
  assert(!s.calibrated);
  memset(p,0,sizeof(p));word(p+4,16384);
  for(unsigned i=1;i<=220;++i) RobotIMU_Update(&s,p,0x70,12000+i*10,1);
  assert(s.calibrated && fabsf(s.temperature_c-21.0f)<0.01f);
  RobotIMU_Init(&s);RobotIMU_Update(&s,p,0x70,0xfffffff5U,1);
  RobotIMU_Update(&s,p,0x70,5U,1);assert(RobotIMU_Fresh(&s,10));
  /* Left side up by 30deg is sensor -X gravity with this board mounting. */
  RobotIMU_Init(&s);word(p,-8192);word(p+4,14189);
  RobotIMU_Update(&s,p,0x70,10,1);assert(fabsf(s.roll-0.5236f)<0.001f);
  RobotIMU_Init(&s);memset(p,0,sizeof(p));word(p+4,16384);
  for(unsigned i=1;i<=400;++i) {
    word(p+8,(int16_t)(i%2?300:-300));RobotIMU_Update(&s,p,0x68,i*10,1);
  }
  assert(!s.calibrated); /* shaking below instantaneous threshold still fails variance */
  puts("PASS: IMU mounting axes, units, 6050/6500 temperature, stationary calibration, movement/gap rejection, wrap");
  return 0;
}

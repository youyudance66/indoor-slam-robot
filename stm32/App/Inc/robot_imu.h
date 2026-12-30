#ifndef ROBOT_IMU_H
#define ROBOT_IMU_H
#include <stdint.h>
typedef struct {
  float accel[3],gyro[3],bias[3],sum[3],sum_sq[3];
  float roll,pitch,yaw,temperature_c;
  uint32_t sample_ms;
  uint16_t samples;
  uint8_t valid,calibrated,attitude_ready;
} RobotIMU;
void RobotIMU_Init(RobotIMU *s);
void RobotIMU_Recalibrate(RobotIMU *s);
/* 14-byte big-endian burst from 0x3B, +/-2g and +/-500deg/s.
 * Output axes: robot x forward, y left, z up; SI units (m/s2, rad/s).
 * stationary must also require DISARM and stationary wheel encoders. */
void RobotIMU_Update(RobotIMU *s,const uint8_t raw[14],uint8_t who,uint32_t now,int stationary);
int RobotIMU_Fresh(const RobotIMU *s,uint32_t now);
#endif

#ifndef ROBOT_MPU_H
#define ROBOT_MPU_H
#include "robot_imu.h"
typedef struct {
  RobotIMU imu;
  uint32_t next_ms,last_attempt_ms,errors;
  uint8_t phase,address,who,config_step;
  // I²C 接收缓冲必须保留到回调完成；同时保留发起采样时的静止状态。
  uint8_t raw[14],sample_stationary;
  volatile uint8_t rx_pending,rx_result;
  volatile uint32_t completed_ms;
} RobotMPU;
/* The object must outlive I2C2 transfers; this driver owns I2C2 callbacks. */
void RobotMPU_Init(RobotMPU *m,uint32_t now);
/* Foreground ONLY. Bulk samples are interrupt-driven; probe/config remain
 * bounded transactions. No HAL_Delay and no overlapping transfers. */
void RobotMPU_Poll(RobotMPU *m,uint32_t now,int stationary);
#endif

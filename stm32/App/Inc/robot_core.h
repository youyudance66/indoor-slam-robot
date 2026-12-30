#ifndef ROBOT_CORE_H
#define ROBOT_CORE_H
#include <stdint.h>
#include "robot_pid.h"
enum {
  ROBOT_FAULT_CONFIG=1U, ROBOT_FAULT_ESTOP=2U, ROBOT_FAULT_STALL_LEFT=4U,
  ROBOT_FAULT_STALL_RIGHT=8U, ROBOT_FAULT_UNDERVOLT=16U,
  ROBOT_FAULT_BATTERY=32U, ROBOT_FAULT_TIMING=64U,
  ROBOT_FAULT_RX_OVERFLOW=128U, ROBOT_FAULT_ENCODER=256U
};
typedef struct {
  float wheel_diameter_m, track_width_m;
  uint32_t counts_per_rev;
  int8_t left_encoder_sign, right_encoder_sign;
  uint8_t hardware_confirmed, battery_required;
  uint16_t battery_warn_mv, battery_stop_mv, battery_hysteresis_mv;
  float max_linear_mps, max_angular_radps, max_wheel_mps;
  float acceleration_mps2, max_duty, filter_alpha;
  float kp, ki, kd, integral_limit;
} RobotConfig;
typedef struct {
  uint16_t elapsed_ms;
  uint8_t move_ticks, move_counts;
  int8_t direction;
  uint8_t right_forward_boost, turn_transfer_eligible, turn60_boost;
  uint16_t transfer_ms;
  float transfer_duty;
} RobotStartAssist;
typedef struct {
  float floor;
  uint16_t still_ms, pulse_ms, moving_ms, driven_ms;
  int8_t direction;
  uint8_t pulses;
} RobotTurnAssist;
typedef struct {
  RobotConfig config;
  RobotPID pid_left, pid_right;
  RobotStartAssist assist_left, assist_right;
  RobotTurnAssist turn_left, turn_right;
  uint16_t assist_quiet_ms;
  // 原始计数是 16 位循环值；累计有符号增量另存，不随定时器回绕清零。
  uint16_t previous_left, previous_right;
  int64_t total_left, total_right;
  // 实际轮速、目标轮速和斜坡轮速都用 m/s；占空比为无量纲有符号比例。
  float speed_left, speed_right, target_left, target_right;
  float ramp_left, ramp_right, duty_left, duty_right;
  float x_m, y_m, yaw_rad;
  float linear_mps,angular_radps,gyro_z_radps,gyro_weight;
  uint32_t gyro_ms,velocity_lease_ms;
  uint8_t gyro_valid,fusion_active;
  // 三个时间戳分别监测控制节拍、命令有效期和前台运行情况。
  uint32_t last_tick_ms, last_velocity_ms, last_foreground_ms;
  uint32_t stall_left_ms, stall_right_ms, polarity_ms;
  uint32_t battery_time_ms, undervolt_since_ms;
  uint16_t faults, battery_mv;
  uint8_t configured, enabled, timed_out, battery_valid, battery_warning, undervolt_pending;
} RobotCore;
/* All methods are single-context. Embedded adapter excludes timer IRQ around
 * main-context access; portable tests need no HAL. */
void RobotCore_Init(RobotCore *r, const RobotConfig *cfg, uint32_t now_ms);
void RobotCore_Tick(RobotCore *r, uint32_t now_ms, uint16_t left_raw, uint16_t right_raw);
int RobotCore_Enable(RobotCore *r, int enable);
int RobotCore_SetVelocity(RobotCore *r, float linear_mps, float angular_radps, uint32_t now_ms);
int RobotCore_SetVelocityLease(RobotCore *r,float v,float w,uint32_t now,uint32_t lease_ms);
void RobotCore_SetGyro(RobotCore *r,float z_radps,uint32_t sample_ms,int valid);
void RobotCore_Stop(RobotCore *r);
void RobotCore_LatchFault(RobotCore *r, uint16_t faults);
int RobotCore_ClearFaults(RobotCore *r);
int RobotCore_ResetOdometry(RobotCore *r);
void RobotCore_BatterySample(RobotCore *r, int valid, uint16_t mv, uint32_t now_ms);
void RobotCore_ForegroundAlive(RobotCore *r, uint32_t now_ms);
int RobotCore_SetPID(RobotCore *r, unsigned wheel, float kp, float ki, float kd);
int32_t RobotCore_EncoderDelta(uint16_t current, uint16_t previous);
#endif

#include "robot_pid.h"
#include <math.h>
static float clamp(float v, float limit) { return fminf(limit, fmaxf(-limit, v)); }
void RobotPID_Reset(RobotPID *p)
{
  p->integral = 0.0f;
  p->previous_measurement = 0.0f;
  p->initialized = 0;
}
// 输入为目标和实测轮速（m/s），输出为带方向的占空比比例。
float RobotPID_Step(RobotPID *p, float target, float measurement, float dt)
{
  if (!isfinite(target) || !isfinite(measurement) || !isfinite(dt) || dt <= 0.0f || target == 0.0f)
  { RobotPID_Reset(p); return 0.0f; }
  float error = target - measurement;
  if (p->integral * target < 0.0f) p->integral = 0.0f;
  // 微分对测量值计算，避免目标速度阶跃直接进入微分项。
  float derivative = p->initialized ? -(measurement - p->previous_measurement) / dt : 0.0f;
  // 先计算可能的新积分，再判断它会不会把已经饱和的输出推得更远；零目标会重置控制状态。
  float candidate = clamp(p->integral + p->ki * error * dt, p->integral_limit);
  float pd = p->kp * error + p->kd * derivative;
  float trial = pd + candidate;
  /* Conditional integration: an error pushing further into saturation cannot wind up. */
  if (!((trial > p->output_limit && error > 0.0f) ||
        (trial < -p->output_limit && error < 0.0f))) p->integral = candidate;
  // 保存本次测量供下一拍使用。最终输出再限幅，硬件层才换算为 PWM 比较值。
  p->previous_measurement = measurement;
  p->initialized = 1;
  return clamp(pd + p->integral, p->output_limit);
}

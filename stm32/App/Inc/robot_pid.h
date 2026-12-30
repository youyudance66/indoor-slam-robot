#ifndef ROBOT_PID_H
#define ROBOT_PID_H
typedef struct {
  float kp, ki, kd, integral_limit, output_limit;
  float integral, previous_measurement;
  unsigned initialized;
} RobotPID;
void RobotPID_Reset(RobotPID *pid);
float RobotPID_Step(RobotPID *pid, float target, float measurement, float dt);
#endif

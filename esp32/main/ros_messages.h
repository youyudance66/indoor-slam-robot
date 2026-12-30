#pragma once
#include "control_gate.h"
#include "telemetry_bridge.h"
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/battery_state.h>
#include <diagnostic_msgs/msg/diagnostic_array.h>
typedef struct {
 nav_msgs__msg__Odometry odom;
 sensor_msgs__msg__Imu imu;
 sensor_msgs__msg__BatteryState battery;
 diagnostic_msgs__msg__DiagnosticArray diagnostics;
} RosMessages;
/* This separate best-effort sample never adds bytes to wheel telemetry. */
typedef struct {
 diagnostic_msgs__msg__DiagnosticArray message;
 diagnostic_msgs__msg__DiagnosticStatus status;
 diagnostic_msgs__msg__KeyValue values[2];
 char text[112];
} RosStopDiagnostic;
uint32_t RosMessages_StopDiagnostic(RosStopDiagnostic *out,const RosMessages *m,ControlStopTrace trace,uint64_t now_us,int64_t epoch_offset_ns);
bool RosMessages_Init(RosMessages *m);
void RosMessages_Fini(RosMessages *m);
void RosMessages_Odom(RosMessages *m,const TelemetryOdom *o);
void RosMessages_Imu(RosMessages *m,const TelemetryImu *i);
void RosMessages_Battery(RosMessages *m,const TelemetryBattery *b);
void RosMessages_Wheels(RosMessages *m,const WheelTrace *w,uint64_t now_us,int64_t epoch_offset_ns);
void RosMessages_Diagnostics(RosMessages *m,const TelemetrySnapshot *s,uint64_t now_us,int64_t epoch_offset_ns,bool synced);

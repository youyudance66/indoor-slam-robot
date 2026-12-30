#pragma once
#include "control_gate.h"
#include <geometry_msgs/msg/twist_stamped.h>
bool ControlRos_InitMessage(geometry_msgs__msg__TwistStamped *message);
void ControlRos_Decode(const geometry_msgs__msg__TwistStamped *message,uint64_t received_ms,ControlCommand *out);

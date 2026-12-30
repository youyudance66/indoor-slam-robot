#ifndef ROS_PROBE_H
#define ROS_PROBE_H
#include <stdbool.h>
#include <stdint.h>

bool RosProbe_Start(void);
void RosProbe_Report(uint32_t now);
#endif

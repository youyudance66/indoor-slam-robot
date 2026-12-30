#pragma once
#include <stdbool.h>
#include "rear_lidar_guard.h"
RearLidarView LidarBridge_GuardRead(uint64_t now);
#ifdef ROBOT_GUARDED_MOTION
typedef struct { RearLidarView rear,front,turn; } LidarGuardViews;
LidarGuardViews LidarBridge_GuardViews(uint64_t now);
#endif

/* Call once, after the shared Wi-Fi startup. */
bool LidarBridge_Start(void);

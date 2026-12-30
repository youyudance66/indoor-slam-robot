#ifndef ROBOT_APP_H
#define ROBOT_APP_H
#include "main.h"
HAL_StatusTypeDef RobotApp_Init(void);
void RobotApp_Poll(void);
/* Integer printf formats supported; output is encapsulated in MSG_LOG frames. */
int RobotApp_Logf(const char *format, ...);
/* Clock-guarded, no waits; usable before app init and from fault handlers. */
void RobotBoard_EmergencyStop(void);
#endif

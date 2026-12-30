/* Arm C library runtime for standalone Keil builds. Formatting stays in the
 * existing UART frame queue; no printf/semihosting transport is installed. */
#if defined(__ARMCC_VERSION)
#include "robot_app.h"

// 强制选用无需调试器的 C 库运行方式，拔掉 ST-LINK 后也可以独立运行。
__asm(".global __use_no_semihosting\n");
__asm(".global __ARM_use_no_argv\n");

// 如果 C 运行时进入退出流程，先停电机，再停在死循环里。
__attribute__((noreturn)) void _sys_exit(int status)
{
  (void)status;
  RobotBoard_EmergencyStop();
  for (;;) { }
}

void _ttywrch(int ch)
{
  (void)ch;
}
#endif

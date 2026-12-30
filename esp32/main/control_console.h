#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef enum { CONSOLE_NONE, CONSOLE_ARM, CONSOLE_STOP, CONSOLE_INVALID } ConsoleAction;
typedef struct {char line[32];size_t used;bool invalid;} ControlConsole;
ConsoleAction ControlConsole_Byte(ControlConsole *console,uint8_t byte,uint32_t *challenge);

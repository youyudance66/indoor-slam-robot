#ifndef WIFI_PROBE_H
#define WIFI_PROBE_H
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
esp_err_t WifiProbe_Start(void);
void WifiProbe_Poll(uint32_t now);
void WifiProbe_Report(uint32_t now);
bool WifiProbe_IsOnline(void);
#endif

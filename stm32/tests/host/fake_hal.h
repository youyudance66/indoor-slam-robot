#ifndef FAKE_HAL_H
#define FAKE_HAL_H
#include <stdint.h>
#include <stddef.h>
typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
typedef struct { uint32_t counter, arr, compare[5]; } TIM_HandleTypeDef;
typedef struct { int unused; } UART_HandleTypeDef;
#define TIM_CHANNEL_1 1U
#define TIM_CHANNEL_4 4U
#define TIM_CHANNEL_3 3U
#define TIM_CHANNEL_ALL 0xffffU
#define __HAL_TIM_SET_COUNTER(h, v) ((h)->counter = (v))
#define __HAL_TIM_GET_COUNTER(h) ((h)->counter)
#define __HAL_TIM_GET_AUTORELOAD(h) ((h)->arr)
#define __HAL_TIM_SET_COMPARE(h, ch, v) ((h)->compare[ch] = (v))
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *h, uint32_t ch);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t ch);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, const uint8_t *p, uint16_t n, uint32_t timeout);
void HAL_Delay(uint32_t ms);
#endif

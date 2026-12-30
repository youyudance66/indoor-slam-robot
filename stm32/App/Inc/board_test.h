#ifndef BOARD_TEST_H
#define BOARD_TEST_H
#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"

/* Set to 1 for a 10-second bench test; normal firmware leaves this at 0. */
#ifndef BOARD_SELF_TEST
#define BOARD_SELF_TEST 0
#endif

typedef struct {
  uint16_t left;   /* TIM4 PB6/PB7 */
  uint16_t right;  /* TIM2 PA0/PA1 */
} EncoderCounts;

/* Call once after MX_TIMx_Init; centers encoders at 32768 and starts PWM outputs at 0%. */
HAL_StatusTypeDef Board_TestStart(void);
/* Blocking USART1 output, for thread/main context with SysTick running. */
HAL_StatusTypeDef Board_Print(const char *text);
EncoderCounts Encoder_Read(void);
HAL_StatusTypeDef Encoder_PrintTest(void);
/* 0..1000 per wheel: 0=0%, 250=25%, 1000=100%. Invalid input changes neither. */
HAL_StatusTypeDef PWM_SetDuty(uint16_t left_permille, uint16_t right_permille);
/* Signed modulo delta; requires fewer than 32768 counts between samples. */
int32_t Encoder_Delta16(uint16_t current, uint16_t previous);
HAL_StatusTypeDef Board_RunSelfTest(void);

#ifdef __cplusplus
}
#endif
#endif

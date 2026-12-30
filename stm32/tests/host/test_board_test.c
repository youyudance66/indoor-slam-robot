/* Compile the actual board_test.c against fake HAL; no board is required. */
#include "board_test.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
TIM_HandleTypeDef htim3, htim2, htim4;
UART_HandleTypeDef huart1;
static HAL_StatusTypeDef uart_status = HAL_OK, timer_status = HAL_OK;
static unsigned calls, bytes, encoder_starts, pwm_starts, elapsed;
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *h, uint32_t ch)
{ (void)h; assert(ch == TIM_CHANNEL_ALL); ++encoder_starts; return timer_status; }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t ch)
{ assert(h == &htim3); assert(ch == TIM_CHANNEL_1 || ch == TIM_CHANNEL_3); ++pwm_starts; return timer_status; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, const uint8_t *p, uint16_t n, uint32_t timeout)
{ assert(h == &huart1 && p != NULL && n <= 128 && timeout == 100); ++calls; bytes += n; return uart_status; }
void HAL_Delay(uint32_t ms) { elapsed += ms; }
int main(void)
{
  htim3.arr = 3599;
  htim2.counter = 123;
  htim4.counter = 456;
  EncoderCounts counts = Encoder_Read();
  assert(counts.left == 456 && counts.right == 123);
  assert(htim2.counter == 123 && htim4.counter == 456);
  assert(Board_TestStart() == HAL_OK);
  assert(htim2.counter == 32768 && htim4.counter == 32768);
  assert(encoder_starts == 2 && pwm_starts == 2);
  assert(PWM_SetDuty(250, 750) == HAL_OK);
  assert(htim3.compare[3] == 900 && htim3.compare[1] == 2700);
  assert(PWM_SetDuty(1001, 0) == HAL_ERROR);
  assert(htim3.compare[3] == 900 && htim3.compare[1] == 2700);
  assert(PWM_SetDuty(0, 1001) == HAL_ERROR);
  assert(htim3.compare[3] == 900 && htim3.compare[1] == 2700);
  assert(PWM_SetDuty(0, 1000) == HAL_OK);
  assert(htim3.compare[3] == 0 && htim3.compare[1] == 3600);
  assert(Encoder_Delta16(3, 65534) == 5);
  assert(Encoder_Delta16(65534, 3) == -5);
  assert(Encoder_Delta16(100, 100) == 0);
  assert(Encoder_Delta16(32767, 0) == 32767);
  assert(Encoder_Delta16(0, 32767) == -32767);
  assert(Board_Print(NULL) == HAL_ERROR);
  assert(Board_Print("") == HAL_OK && calls == 0);
  char message[301]; memset(message, 'x', 300); message[300] = '\0';
  assert(Board_Print(message) == HAL_OK && calls == 3 && bytes == 300);
  assert(Encoder_PrintTest() == HAL_OK);
  uart_status = HAL_TIMEOUT;
  assert(Board_Print("x") == HAL_TIMEOUT);
  assert(Board_RunSelfTest() == HAL_ERROR);
  assert(htim3.compare[1] == 0 && htim3.compare[3] == 0);
  uart_status = HAL_OK;
  elapsed = 0;
  assert(Board_RunSelfTest() == HAL_OK && elapsed == 10000);
  assert(htim3.compare[1] == 0 && htim3.compare[3] == 0);
  timer_status = HAL_ERROR;
  assert(Board_TestStart() == HAL_ERROR);
  puts("PASS: PWM boundaries, invalid input, encoder wrap, UART chunks/errors, self-test stop.");
  return 0;
}

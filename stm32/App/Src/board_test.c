#include "board_test.h"
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim4;

// 这是正常固件和 SelfTest 共用的硬件初始化：启动编码器和零占空比的 PWM。
HAL_StatusTypeDef Board_TestStart(void)
{
  __HAL_TIM_SET_COUNTER(&htim2, 32768);
  __HAL_TIM_SET_COUNTER(&htim4, 32768);
  if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK) return HAL_ERROR;
  if (HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK) return HAL_ERROR;
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) return HAL_ERROR;
  /* HAL_TIM_PWM_Start also enables the selected TIM3 output channels. */
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3) != HAL_OK) return HAL_ERROR;
  return HAL_OK;
}

// 自检通过串口输出可直接看的文本，与正常底板使用的二进制帧分开。
HAL_StatusTypeDef Board_Print(const char *text)
{
  if (text == NULL) return HAL_ERROR;
  size_t remaining = strlen(text);
  while (remaining != 0U)
  {
    uint16_t chunk = (uint16_t)(remaining > 128U ? 128U : remaining);
    HAL_StatusTypeDef status = HAL_UART_Transmit(&huart1, (const uint8_t *)text, chunk, 100U);
    if (status != HAL_OK) return status;
    text += chunk;
    remaining -= chunk;
  }
  return HAL_OK;
}

EncoderCounts Encoder_Read(void)
{
  EncoderCounts counts;
  /* Sequential reads; the two timers do not form an atomic snapshot. */
  counts.left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  counts.right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
  return counts;
}

HAL_StatusTypeDef Encoder_PrintTest(void)
{
  EncoderCounts counts = Encoder_Read();
  char line[64];
  int len = snprintf(line, sizeof(line), "ENC L(TIM4)=%u R(TIM2)=%u\r\n",
                     (unsigned)counts.left, (unsigned)counts.right);
  if (len < 0 || (size_t)len >= sizeof(line)) return HAL_ERROR;
  return Board_Print(line);
}

// 自检接口直接设置 PWM，不经过速度反馈和 PI，不能拿来与正常闭环同时驱动电机。
HAL_StatusTypeDef PWM_SetDuty(uint16_t left_permille, uint16_t right_permille)
{
  if (left_permille > 1000U || right_permille > 1000U) return HAL_ERROR;
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim3) + 1U;
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, period * left_permille / 1000U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, period * right_permille / 1000U);
  return HAL_OK;
}

int32_t Encoder_Delta16(uint16_t current, uint16_t previous)
{
  uint32_t delta = (uint16_t)(current - previous);
  return delta >= 32768U ? (int32_t)delta - 65536 : (int32_t)delta;
}

// 用于检查底板的基础外设和输出，和网页导航的运行入口无关。
HAL_StatusTypeDef Board_RunSelfTest(void)
{
  if (PWM_SetDuty(250, 750) != HAL_OK) return HAL_ERROR;
  for (uint32_t sample = 0; sample < 100U; ++sample)
  {
    if (Encoder_PrintTest() != HAL_OK)
    {
      (void)PWM_SetDuty(0, 0);
      return HAL_ERROR;
    }
    HAL_Delay(100);
  }
  (void)PWM_SetDuty(0, 0);
  return Board_Print("Self-test complete; PWM=0%\r\n");
}

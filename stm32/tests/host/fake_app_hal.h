#ifndef FAKE_APP_HAL_H
#define FAKE_APP_HAL_H
#include <stdint.h>
#include <stddef.h>
typedef enum {RESET=0,SET=1} FlagStatus;
typedef enum {HAL_OK=0,HAL_ERROR=1,HAL_BUSY=2,HAL_TIMEOUT=3} HAL_StatusTypeDef;
typedef enum {GPIO_PIN_RESET=0,GPIO_PIN_SET=1} GPIO_PinState;
typedef struct {uint32_t CCER,CCR1,CCR3,CNT,ARR,SR;} TIM_TypeDef;
typedef struct {uint32_t BRR,ODR;} GPIO_TypeDef;
typedef struct {uint32_t APB1ENR,APB2ENR;} RCC_TypeDef;
typedef struct {uint32_t DEMCR;} CoreDebug_Type;
typedef struct {uint32_t CTRL,CYCCNT;} DWT_Type;
typedef struct {TIM_TypeDef *Instance;} TIM_HandleTypeDef;
typedef struct {void *Instance;unsigned RxState;uint32_t ErrorCode;} UART_HandleTypeDef;
typedef struct {void *Instance;} ADC_HandleTypeDef;
typedef struct {void *Instance;} I2C_HandleTypeDef;
typedef enum {I2C2_EV_IRQn=33,I2C2_ER_IRQn=34} IRQn_Type;
#define I2C_FLAG_BUSY 1U
#define I2C_MEMADD_SIZE_8BIT 1U
#define I2C_IT_BUF 0x0400U
#define I2C_IT_EVT 0x0200U
#define I2C_IT_ERR 0x0100U
uint32_t Fake_I2C_Busy(void);
#define __HAL_I2C_GET_FLAG(h,f) ((void)(h),(void)(f),Fake_I2C_Busy())
void HAL_NVIC_DisableIRQ(IRQn_Type);
void Fake_I2C_DisableIT(I2C_HandleTypeDef *,uint32_t);
#define __HAL_I2C_DISABLE_IT(h,it) Fake_I2C_DisableIT((h),(it))
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *);
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *);
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *,uint16_t,uint16_t,uint16_t,uint8_t *,uint16_t,uint32_t);
HAL_StatusTypeDef HAL_I2C_Mem_Read_IT(I2C_HandleTypeDef *,uint16_t,uint16_t,uint16_t,uint8_t *,uint16_t);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *,uint16_t,uint16_t,uint16_t,uint8_t *,uint16_t,uint32_t);
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *);
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *);
typedef struct {void *Instance;struct {uint32_t Prescaler,Reload;} Init;} IWDG_HandleTypeDef;
extern TIM_TypeDef fake_tim1,fake_tim2,fake_tim3,fake_tim4;
extern GPIO_TypeDef fake_gpioa,fake_gpiob;
extern RCC_TypeDef fake_rcc;
extern CoreDebug_Type fake_debug;
extern DWT_Type fake_dwt;
extern uint32_t SystemCoreClock;
#define TIM1 (&fake_tim1)
#define TIM2 (&fake_tim2)
#define TIM3 (&fake_tim3)
#define TIM4 (&fake_tim4)
#define GPIOA (&fake_gpioa)
#define GPIOB (&fake_gpiob)
#define RCC (&fake_rcc)
#define CoreDebug (&fake_debug)
#define DWT (&fake_dwt)
#define USART1 ((void *)0x1234)
#define IWDG ((void *)0x5678)
#define GPIO_PIN_3 (1U<<3)
#define GPIO_PIN_4 (1U<<4)
#define GPIO_PIN_5 (1U<<5)
#define GPIO_PIN_7 (1U<<7)
#define GPIO_PIN_12 (1U<<12)
#define GPIO_PIN_13 (1U<<13)
#define GPIO_PIN_14 (1U<<14)
#define RCC_APB1ENR_TIM3EN 1U
#define RCC_APB2ENR_IOPAEN 1U
#define TIM_CCER_CC1E 1U
#define TIM_CCER_CC3E (1U<<8)
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_3 8U
#define TIM_FLAG_UPDATE 1U
#define HAL_UART_STATE_READY 0U
#define HAL_UART_ERROR_NONE 0U
#define HAL_UART_ERROR_NE 2U
#define HAL_UART_ERROR_FE 4U
#define HAL_UART_ERROR_ORE 8U
#define IWDG_PRESCALER_64 64U
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
#define __DMB() __asm__ volatile("":::"memory")
#define __HAL_DBGMCU_FREEZE_IWDG() ((void)0)
#define __HAL_TIM_SET_COMPARE(h,c,v) do {if ((c)==TIM_CHANNEL_1) (h)->Instance->CCR1=(v); else (h)->Instance->CCR3=(v);} while(0)
#define __HAL_TIM_GET_COUNTER(h) ((h)->Instance->CNT)
#define __HAL_TIM_SET_COUNTER(h,v) ((h)->Instance->CNT=(v))
#define __HAL_TIM_CLEAR_FLAG(h,f) ((h)->Instance->SR &= ~(f))
uint32_t HAL_GetTick(void);
void HAL_GPIO_WritePin(GPIO_TypeDef *,uint16_t,GPIO_PinState);
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *,const uint8_t *,uint16_t);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *,uint8_t *,uint16_t);
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *);
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *);
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *,uint32_t);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *);
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *);
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *);
HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef *);
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *);
#endif

/* Execute the REAL embedded adapter and callbacks with fake HAL/registers. */
#include "robot_app.h"
#include "robot_protocol.h"
#include "robot_core.h"
#include "robot_config.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
TIM_TypeDef fake_tim1,fake_tim2,fake_tim3,fake_tim4;
GPIO_TypeDef fake_gpioa,fake_gpiob;
RCC_TypeDef fake_rcc={1,1};
CoreDebug_Type fake_debug;
DWT_Type fake_dwt;
uint32_t SystemCoreClock=72000000;
TIM_HandleTypeDef htim1={TIM1},htim2={TIM2},htim3={TIM3},htim4={TIM4};
UART_HandleTypeDef huart1={.Instance=USART1,.RxState=HAL_UART_STATE_READY};
ADC_HandleTypeDef hadc1;
I2C_HandleTypeDef hi2c2;
static int fake_mpu_present;
static int16_t fake_gyro_z;
static uint8_t *fake_mpu_buffer;
static unsigned fake_blocking_samples;
__attribute__((weak)) void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *h) {(void)h;}
__attribute__((weak)) void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *h) {(void)h;}
uint32_t Fake_I2C_Busy(void) {return fake_mpu_buffer!=NULL;}
void HAL_NVIC_DisableIRQ(IRQn_Type irq) {assert(irq==I2C2_EV_IRQn || irq==I2C2_ER_IRQn);}
void Fake_I2C_DisableIT(I2C_HandleTypeDef *h,uint32_t sources) {(void)h;(void)sources;}
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *h) {(void)h;return HAL_OK;}
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *h) {(void)h;fake_mpu_buffer=NULL;return HAL_OK;}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *h,uint16_t a,uint16_t r,uint16_t s,uint8_t *p,uint16_t n,uint32_t t)
{
  (void)h;assert(t==3 && s==1);
  if(!fake_mpu_present || a!=0xd0) return HAL_ERROR;
  if(r==0x75) {assert(n==1);*p=0x68;}
  else {assert(r==0x3b && n==14);++fake_blocking_samples;memset(p,0,n);p[4]=0x40;p[12]=(uint8_t)((uint16_t)fake_gyro_z>>8);p[13]=(uint8_t)fake_gyro_z;}
  return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Read_IT(I2C_HandleTypeDef *h,uint16_t a,uint16_t r,uint16_t s,uint8_t *p,uint16_t n)
{
  assert(h==&hi2c2 && a==0xd0 && r==0x3b && s==1 && n==14 && !fake_mpu_buffer);
  if(!fake_mpu_present) return HAL_ERROR;
  fake_mpu_buffer=p;return HAL_OK;
}
static void complete_mpu_transfer(void)
{
  if(!fake_mpu_buffer) return;
  uint8_t *p=fake_mpu_buffer;fake_mpu_buffer=NULL;
  if(!fake_mpu_present) HAL_I2C_ErrorCallback(&hi2c2);
  else {memset(p,0,14);p[4]=0x40;p[12]=(uint8_t)((uint16_t)fake_gyro_z>>8);p[13]=(uint8_t)fake_gyro_z;HAL_I2C_MemRxCpltCallback(&hi2c2);}
}
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h,uint16_t a,uint16_t r,uint16_t s,uint8_t *p,uint16_t n,uint32_t t)
{(void)h;(void)a;(void)r;(void)s;(void)p;(void)n;assert(t==3);return fake_mpu_present?HAL_OK:HAL_ERROR;}
static uint32_t now_ms,adc_raw=3100;
static uint8_t *rx_address;
static const uint8_t *tx_address;
static uint16_t tx_length;
static uint8_t tx_original[ROBOT_MAX_FRAME],last_status[60];
static uint8_t last_motion[24],last_imu[40];
static uint8_t last_ack_command,last_ack_result;
static unsigned ack_count,watchdog_refreshes,abort_count;
static unsigned tx_starts,uart_log_count;
static unsigned long last_uart_log_count,last_uart_log_flags;
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
uint32_t HAL_GetTick(void) {return now_ms;}
void HAL_GPIO_WritePin(GPIO_TypeDef *port,uint16_t pins,GPIO_PinState value)
{if(value) port->ODR|=pins; else port->ODR&=~(uint32_t)pins;}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n)
{assert(u==&huart1 && n==1 && u->RxState==HAL_UART_STATE_READY); rx_address=p; u->RxState=1; u->ErrorCode=0; return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *u,const uint8_t *p,uint16_t n)
{assert(u==&huart1 && !tx_address && n<=ROBOT_MAX_FRAME); ++tx_starts; tx_address=p; tx_length=n; memcpy(tx_original,p,n); return HAL_OK;}
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *u)
{assert(u==&huart1); tx_address=NULL; ++abort_count; return HAL_OK;}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u)
{u->RxState=HAL_UART_STATE_READY; u->ErrorCode=0; return HAL_OK;}
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *h) {(void)h;return HAL_OK;}
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *h) {(void)h;return HAL_OK;}
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *h,uint32_t t) {(void)h;assert(t==2);return HAL_OK;}
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *h) {(void)h;return adc_raw;}
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h) {(void)h;return HAL_OK;}
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h)
{assert(h==&htim1 && h->Instance->CNT==0 && !(h->Instance->SR & TIM_FLAG_UPDATE));return HAL_OK;}
HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef *h) {assert(h->Init.Reload==1249);return HAL_OK;}
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *h) {(void)h;++watchdog_refreshes;return HAL_OK;}
HAL_StatusTypeDef Board_TestStart(void)
{fake_tim2.CNT=fake_tim4.CNT=32768;fake_tim3.ARR=3599;return HAL_OK;}
static void captured(void *ctx,uint8_t cmd,const uint8_t *p,uint8_t len)
{
  (void)ctx;
  if(cmd==MSG_ACK) {assert(len==2);last_ack_command=p[0];last_ack_result=p[1];++ack_count;}
  if(cmd==MSG_STATUS) {assert(len==60);memcpy(last_status,p,60);}
  if(cmd==MSG_MOTION) {assert(len==24);memcpy(last_motion,p,24);}
  if(cmd==MSG_IMU) {assert(len==40);memcpy(last_imu,p,40);}
  if(cmd==MSG_LOG && len>=8 && !memcmp(p,"UART RX ",8)) {
    char text[ROBOT_MAX_PAYLOAD+1];memcpy(text,p,len);text[len]=0;
    assert(sscanf(text,"UART RX n=%lu flags=0x%lx",&last_uart_log_count,&last_uart_log_flags)==2);
    ++uart_log_count;
  }
}
static void complete_tx(void)
{
  if(!tx_address) return;
  assert(!memcmp(tx_address,tx_original,tx_length)); /* async buffer lifetime */
  RobotParser capture; RobotParser_Init(&capture,captured,NULL);
  for(unsigned i=0;i<tx_length;++i) RobotParser_Feed(&capture,tx_address[i],now_ms);
  tx_address=NULL;
  HAL_UART_TxCpltCallback(&huart1);
}
static void drain(void)
{for(unsigned i=0;i<12;++i) {complete_mpu_transfer();RobotApp_Poll();complete_tx();}}
static void inject(const uint8_t *p,size_t n)
{
  for(size_t i=0;i<n;++i) {assert(rx_address && huart1.RxState==1);*rx_address=p[i];huart1.RxState=HAL_UART_STATE_READY;HAL_UART_RxCpltCallback(&huart1);}
}
static void request(uint8_t cmd,const uint8_t *p,uint8_t len,uint8_t expected)
{
  uint8_t frame[ROBOT_MAX_FRAME];size_t n=RobotFrame_Encode(cmd,p,len,frame,sizeof(frame));
  unsigned before=ack_count;inject(frame,n);drain();
  assert(ack_count==before+1 && last_ack_command==cmd && last_ack_result==expected);
}
static void advance(unsigned milliseconds,int poll)
{
  for(unsigned i=0;i<milliseconds;i+=10) {now_ms+=10;HAL_TIM_PeriodElapsedCallback(&htim1);if(poll)drain();}
}
static void velocity(int16_t v,int16_t w)
{uint8_t p[4];Robot_PutU16(p,(uint16_t)v);Robot_PutU16(p+2,(uint16_t)w);request(CMD_VELOCITY,p,4,REPLY_OK);}
int main(void)
{
  fake_tim1.SR=TIM_FLAG_UPDATE;fake_tim1.CNT=99; /* leftover HAL init UG */
  assert(RobotApp_Init()==HAL_OK);drain();
  request(CMD_QUERY,NULL,0,REPLY_OK);
  assert((Robot_GetU16(last_status+4)&1) && Robot_GetU16(last_status+6)==0);
  assert(Robot_GetU16(last_status+36)>7400 && Robot_GetU16(last_status+36)<7600);
  request(CMD_IMU,NULL,0,REPLY_OK);assert(Robot_GetU16(last_imu+4)==0);
  request(CMD_IMU_CONFIG,(const uint8_t[]){2},1,REPLY_LOCKED);
  const uint8_t arm[]={1,1},disable[]={1,0},clear[]={2,0xa5};
  uint8_t p[4]={100,0,0,0};request(CMD_VELOCITY,p,4,REPLY_LOCKED);
  request(CMD_PERIPHERAL,arm,2,REPLY_OK);velocity(100,6000); /* exact wire limit */
  velocity(100,0);advance(100,1);
  assert((fake_tim3.CCER & (TIM_CCER_CC1E|TIM_CCER_CC3E))==(TIM_CCER_CC1E|TIM_CCER_CC3E));
  /* Both encoders were hand-verified positive for vehicle-forward. The bench
   * motor needs AIN1 low/AIN2 high on the right, BIN1 high/BIN2 low on the left. */
  assert(ROBOT_LEFT_ENCODER_SIGN==1 && ROBOT_RIGHT_ENCODER_SIGN==1);
  if ((fake_gpioa.ODR & (GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_7))!=(GPIO_PIN_3|GPIO_PIN_5))
  { fputs("FAIL: motor GPIO polarity disagrees with bench-confirmed forward encoder signs\n",stderr); return 1; }
  request(CMD_QUERY,NULL,0,REPLY_OK);
  /* At 100 mm/s with no wheel feedback, the initial ramp is outside start assist.
   * The real PWM status must show the same left drive and more right drive. */
  int left_pwm=(int16_t)Robot_GetU16(last_status+38);
  int right_pwm=(int16_t)Robot_GetU16(last_status+40);
  if (left_pwm<88 || left_pwm>90 || right_pwm<104 || right_pwm>106)
  { fprintf(stderr,"FAIL: trial PWM ramp left=%d right=%d (expected about 89/105)\n",left_pwm,right_pwm); return 1; }
  /* Overspeed causes the controller to request reverse torque. The hardware
   * adapter must neutralize both channels for one complete control interval. */
  fake_tim2.CNT+=50;fake_tim4.CNT+=50;advance(10,1);
  assert(!(fake_tim3.CCER & (TIM_CCER_CC1E|TIM_CCER_CC3E)));
  assert(fake_tim3.CCR1==0 && fake_tim3.CCR3==0);
  assert(!(fake_gpioa.ODR & (GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_7)));
  fake_tim2.CNT+=50;fake_tim4.CNT+=50;advance(10,1);
  assert((fake_gpioa.ODR & (GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_7))==(GPIO_PIN_4|GPIO_PIN_7));
  request(CMD_QUERY,NULL,0,REPLY_OK);
  assert((int16_t)Robot_GetU16(last_status+38)<0 && (int16_t)Robot_GetU16(last_status+40)<0);
  request(CMD_ESTOP,NULL,0,REPLY_OK);
  assert(!(fake_tim3.CCER & (TIM_CCER_CC1E|TIM_CCER_CC3E)));
  request(CMD_PERIPHERAL,arm,2,REPLY_LOCKED);
  advance(300,1);request(CMD_PERIPHERAL,clear,2,REPLY_OK);
  request(CMD_PERIPHERAL,arm,2,REPLY_OK);velocity(100,0);advance(100,1);
  unsigned before=ack_count;
  uint8_t bad[]={0xaa,0x55,CMD_ESTOP,0,0};inject(bad,sizeof(bad));drain();assert(ack_count==before);
  advance(400,1);request(CMD_QUERY,NULL,0,REPLY_OK);
  assert(Robot_GetU16(last_status+4)&8U);assert(!(Robot_GetU16(last_status+4)&2U));
  assert(Robot_GetU16(last_status+54)>0); /* bad checksum did not renew watchdog */
  request(CMD_PERIPHERAL,arm,2,REPLY_OK);velocity(100,0);advance(110,0);
  assert(!(fake_tim3.CCER & (TIM_CCER_CC1E|TIM_CCER_CC3E)));
  drain();request(CMD_QUERY,NULL,0,REPLY_OK);
  assert(Robot_GetU16(last_status+6)&ROBOT_FAULT_TIMING);
  request(CMD_PERIPHERAL,clear,2,REPLY_OK);
  /* Overflow is a latched stop, not silent truncation of motor commands. */
  uint8_t noise[300];memset(noise,0,sizeof(noise));inject(noise,sizeof(noise));drain();
  request(CMD_QUERY,NULL,0,REPLY_OK);assert(Robot_GetU16(last_status+6)&ROBOT_FAULT_RX_OVERFLOW);
  assert(Robot_GetU16(last_status+50)>0);request(CMD_PERIPHERAL,clear,2,REPLY_OK);
  /* Preserve the hardware cause before HAL abort/rearm clears ErrorCode.
   * Only Poll may send the diagnostic, and repeated errors must be coalesced. */
  unsigned tx_before=tx_starts,logs_before=uart_log_count;
  /* Real HAL handles RXNE first even when ORE is pending. Its one-byte
   * completion runs before ErrorCallback; rearming here must not erase ORE. */
  huart1.ErrorCode=HAL_UART_ERROR_ORE;*rx_address=0;huart1.RxState=HAL_UART_STATE_READY;
  HAL_UART_RxCpltCallback(&huart1);HAL_UART_ErrorCallback(&huart1);
  assert(tx_starts==tx_before);request(CMD_INFO,NULL,0,REPLY_OK);
  if (uart_log_count!=logs_before+1 || last_uart_log_count!=1 || last_uart_log_flags!=8)
  {fputs("FAIL: deferred UART diagnostic lost the pre-recovery ORE cause\n",stderr);return 1;}
  huart1.ErrorCode=HAL_UART_ERROR_FE|HAL_UART_ERROR_NE;*rx_address=0;huart1.RxState=HAL_UART_STATE_READY;
  HAL_UART_RxCpltCallback(&huart1);HAL_UART_ErrorCallback(&huart1);
  request(CMD_INFO,NULL,0,REPLY_OK);assert(uart_log_count==logs_before+1);
  advance(1000,1);request(CMD_QUERY,NULL,0,REPLY_OK);
  assert(uart_log_count==logs_before+2 && last_uart_log_count==2 && last_uart_log_flags==6);
  assert(Robot_GetU16(last_status+52)==2);
  request(CMD_PERIPHERAL,disable,2,REPLY_OK);
  /* Gateway freshness: active session rejects legacy motion and repeats.
   * Only accepted, fresh sequence/deadline commands renew the motor lease. */
  uint8_t session[4],g[14];Robot_PutU32(session,0x12345678);
  request(CMD_GATEWAY_SESSION,session,4,REPLY_OK);
  request(CMD_PERIPHERAL,arm,2,REPLY_OK);
  request(CMD_VELOCITY,(const uint8_t[]){100,0,0,0},4,REPLY_LOCKED);
  Robot_PutU32(g,0x12345678);Robot_PutU16(g+4,65535);Robot_PutU32(g+6,now_ms+75);
  Robot_PutU16(g+10,100);Robot_PutU16(g+12,0);
  request(CMD_GATEWAY_VELOCITY,g,14,REPLY_OK);
  request(CMD_GATEWAY_VELOCITY,g,14,REPLY_VALUE);
  Robot_PutU16(g+4,0);Robot_PutU32(g+6,now_ms+75);
  request(CMD_GATEWAY_VELOCITY,g,14,REPLY_OK); /* sequence wraps */
  Robot_PutU16(g+4,1);Robot_PutU32(g+6,now_ms-1);
  request(CMD_GATEWAY_VELOCITY,g,14,REPLY_VALUE);
  Robot_PutU32(g+6,now_ms+501);request(CMD_GATEWAY_VELOCITY,g,14,REPLY_VALUE);
  advance(80,1);request(CMD_QUERY,NULL,0,REPLY_OK);
  assert((Robot_GetU16(last_status+4)&8) && !(Robot_GetU16(last_status+4)&2));
  Robot_PutU32(g+6,now_ms+75);request(CMD_GATEWAY_VELOCITY,g,14,REPLY_LOCKED);
#if ROBOT_START_ASSIST_ENABLED
  /* Confirm the real app's gateway zero command stops both active PWM channels
   * immediately, before another timer interrupt, during a low-speed boost. */
  advance(160,1);request(CMD_PERIPHERAL,arm,2,REPLY_OK);
  Robot_PutU16(g+4,1);Robot_PutU32(g+6,now_ms+200);Robot_PutU16(g+10,46);
  request(CMD_GATEWAY_VELOCITY,g,14,REPLY_OK);advance(120,1);
  assert(fake_tim3.CCR1==504 && fake_tim3.CCR3==432); /* 3600 ticks: right 14%, left 12%. */
  Robot_PutU16(g+4,2);Robot_PutU32(g+6,now_ms+75);Robot_PutU16(g+10,0);
  request(CMD_GATEWAY_VELOCITY,g,14,REPLY_OK);
  assert(!(fake_tim3.CCER & (TIM_CCER_CC1E|TIM_CCER_CC3E)));
  assert(fake_tim3.CCR1==0 && fake_tim3.CCR3==0);
  assert(!(fake_gpioa.ODR & (GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_7)));
  request(CMD_PERIPHERAL,disable,2,REPLY_OK);
#endif
  Robot_PutU32(session,0);request(CMD_GATEWAY_SESSION,session,4,REPLY_OK);
  assert((uint32_t)Robot_GetI32(last_motion)<=now_ms);
  fake_mpu_present=1;advance(3500,1);
  assert(!fake_blocking_samples);
  request(CMD_IMU,NULL,0,REPLY_OK);assert((Robot_GetU16(last_imu+4)&7)==7);
  request(CMD_IMU_CONFIG,(const uint8_t[]){2},1,REPLY_OK);
  fake_gyro_z=6550;advance(200,1);request(CMD_IMU,NULL,0,REPLY_OK);
  assert(Robot_GetU16(last_motion+20)&4);
  assert(Robot_GetI32(last_motion+12)>200); /* calibrated gyro reaches real core pose */
  fake_mpu_present=0;advance(20,1);request(CMD_IMU,NULL,0,REPLY_OK);
  assert(!(Robot_GetU16(last_motion+20)&4)); /* read failure -> encoder fallback */
  assert(Robot_GetU16(last_motion+20)&2); /* requested fusion mode retained */
  request(CMD_IMU_CONFIG,(const uint8_t[]){1},1,REPLY_OK);
  adc_raw=2500;advance(500,1);request(CMD_QUERY,NULL,0,REPLY_OK);
  assert(Robot_GetU16(last_status+6)&ROBOT_FAULT_UNDERVOLT);
  assert(watchdog_refreshes>0);
  /* Keep a TX outstanding beyond its deadline and verify queue recovery. */
  now_ms+=50;RobotApp_Poll();assert(tx_address);now_ms+=101;RobotApp_Poll();assert(abort_count>0);drain();
  /* An error without RXNE must also survive recovery. Fill the entire TX
   * queue before Poll: ISR must not enqueue, and a failed report must retry. */
  logs_before=uart_log_count;
  huart1.ErrorCode=HAL_UART_ERROR_ORE;HAL_UART_ErrorCallback(&huart1);
  for(unsigned i=0;i<8;++i) assert(RobotApp_Logf("fill")>=0);
  advance(1000,0);RobotApp_Poll();complete_tx();drain();
  assert(uart_log_count==logs_before);
  advance(1000,1);
  assert(uart_log_count==logs_before+1 && last_uart_log_count==3 && last_uart_log_flags==8);
  puts("PASS: real app adapter/IRQ, wire limits, TB6612 polarity/reversal, async TX lifetime, ADC, fault latches");
  return 0;
}

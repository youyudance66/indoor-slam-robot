#include "robot_mpu.h"
#include "i2c.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
I2C_HandleTypeDef hi2c2;
static unsigned reads,writes,reinitializations,async_reads,blocking_samples;
static uint8_t address=0x69,identity=0x70,fail,busy,seen_accel2,start_fail,immediate;
static uint8_t *pending_buffer;
static uint32_t tick;
static uint8_t event_irq=1,error_irq=1;
static uint32_t i2c_sources;
static unsigned recovery_rxne_windows;
uint32_t HAL_GetTick(void) {return tick;}
/* Model the vendor's weak defaults until the real MPU module owns callbacks. */
__attribute__((weak)) void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *h) {(void)h;}
__attribute__((weak)) void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *h) {(void)h;}
uint32_t Fake_I2C_Busy(void) {return busy || pending_buffer!=NULL;}
void HAL_NVIC_DisableIRQ(IRQn_Type irq)
{if(irq==I2C2_EV_IRQn) event_irq=0;else {assert(irq==I2C2_ER_IRQn);error_irq=0;}}
void Fake_I2C_DisableIT(I2C_HandleTypeDef *h,uint32_t sources)
{assert(h==&hi2c2);i2c_sources&=~sources;}
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *h)
{(void)h;++reinitializations;event_irq=error_irq=1;i2c_sources=0;return HAL_OK;}
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *h)
{
  assert(h==&hi2c2);
  if(pending_buffer) {
    /* Vendor DeInit sets State=BUSY before disabling PE/calling MspDeInit.
     * Inject RXNE at that boundary: its IRQ cannot drain DR in BUSY state,
     * so a level IRQ could prevent foreground from reaching MspDeInit. */
    ++recovery_rxne_windows;
    if(event_irq && (i2c_sources&(I2C_IT_EVT|I2C_IT_BUF))==(I2C_IT_EVT|I2C_IT_BUF)) {
      fputs("FAIL: RXNE can re-enter I2C IRQ during HAL DeInit recovery\n",stderr);abort();
    }
    assert(!event_irq && !error_irq && !i2c_sources);
  }
  pending_buffer=NULL;return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *h,uint16_t a,uint16_t r,uint16_t sz,uint8_t *p,uint16_t n,uint32_t t)
{
  assert(h==&hi2c2 && sz==1 && t==3 && !busy);++reads;
  if(fail || a!=(uint16_t)address<<1) return HAL_ERROR;
  if(r==0x75) {assert(n==1);*p=identity;}
  else {assert(r==0x3b && n==14);++blocking_samples;memset(p,0,n);p[4]=0x40;}
  return HAL_OK;
}
static void complete(void);
HAL_StatusTypeDef HAL_I2C_Mem_Read_IT(I2C_HandleTypeDef *h,uint16_t a,uint16_t r,uint16_t sz,uint8_t *p,uint16_t n)
{
  assert(h==&hi2c2 && a==(uint16_t)address<<1 && r==0x3b && sz==1 && n==14 && !pending_buffer);
  ++async_reads;
  if(start_fail) return HAL_BUSY;
  i2c_sources=I2C_IT_EVT|I2C_IT_BUF|I2C_IT_ERR;
  pending_buffer=p;if(immediate) complete();return HAL_OK;
}
static void complete(void)
{
  if(!pending_buffer) return;
  uint8_t *p=pending_buffer;pending_buffer=NULL;
  if(fail) HAL_I2C_ErrorCallback(&hi2c2);
  else {i2c_sources=0;memset(p,0,14);p[4]=0x40;HAL_I2C_MemRxCpltCallback(&hi2c2);}
}
static void poll(RobotMPU *m,uint32_t t)
{tick=t;complete();RobotMPU_Poll(m,t,1);}
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h,uint16_t a,uint16_t r,uint16_t sz,uint8_t *p,uint16_t n,uint32_t t)
{
  assert(h==&hi2c2 && a==(uint16_t)address<<1 && sz==1 && n==1 && t==3);++writes;
  if(r==0x1b) assert(*p==8);
  if(r==0x19) assert(*p==9);
  if(r==0x1d) {assert(identity==0x70 && *p==3);seen_accel2=1;}
  return fail ? HAL_TIMEOUT:HAL_OK;
}
int main(void)
{
  RobotMPU m;RobotMPU_Init(&m,0);
  for(unsigned t=0;t<=2600;t+=10) poll(&m,t);
  if(blocking_samples || async_reads<200)
  {fputs("FAIL: periodic IMU sampling still uses the IRQ-blocking bulk read\n",stderr);return 1;}
  assert(m.address==0x69 && m.who==0x70 && m.imu.calibrated && seen_accel2);
  assert(writes==8 && async_reads>200);
  tick=2610;complete();busy=1;unsigned before=reads+async_reads;RobotMPU_Poll(&m,2610,1);
  assert(reads+async_reads==before && !m.imu.valid && m.errors && reinitializations);
  busy=0;address=0x68;identity=0x68;seen_accel2=0;
  for(unsigned t=2620;t<6400;t+=10) poll(&m,t);
  assert(m.imu.calibrated && m.who==0x68 && !seen_accel2);
  fail=1;poll(&m,6400);assert(!m.imu.valid && !m.imu.calibrated);
  before=reads+async_reads;for(unsigned t=6410;t<7300;t+=10) poll(&m,t);
  assert(reads+async_reads==before); /* no retry storm on a missing/shorted device */
  /* An in-flight read owns its stable buffer until completion or cancellation. */
  fail=0;RobotMPU_Init(&m,8000);unsigned t;
  for(t=8000;t<8400 && !pending_buffer;t+=10) {tick=t;RobotMPU_Poll(&m,t,1);}
  assert(pending_buffer);uint8_t *buffer=pending_buffer;before=async_reads;
  unsigned errors=m.errors;uint32_t started=t-10;
  I2C_HandleTypeDef other={0};HAL_I2C_MemRxCpltCallback(&other);
  tick=started+5;RobotMPU_Poll(&m,tick,1);
  assert(pending_buffer==buffer && async_reads==before && m.errors==errors && !m.imu.valid);
  tick=started+10;RobotMPU_Poll(&m,tick,1);
  assert(!pending_buffer && m.errors==errors+1 && !m.imu.valid && recovery_rxne_windows==1);
  HAL_I2C_MemRxCpltCallback(&hi2c2);RobotMPU_Poll(&m,tick+1,1);
  assert(!m.imu.valid && m.errors==errors+1); /* late completion is ignored */
  start_fail=1;RobotMPU_Init(&m,10000);
  for(t=10000;t<10400 && !m.errors;t+=10) {tick=t;RobotMPU_Poll(&m,t,1);}
  assert(m.errors==1 && !pending_buffer && !m.imu.valid);
  /* A callback before the start API returns still publishes a complete sample. */
  start_fail=0;immediate=1;RobotMPU_Init(&m,11000);before=async_reads;
  for(t=11000;t<11400;t+=10) poll(&m,t);
  assert(m.imu.valid && !m.errors && async_reads>before && !pending_buffer);
  /* Capture time is the completion tick, not delayed foreground consumption.
   * Completion wins over a simultaneous timeout; duplicates cannot replace it. */
  immediate=0;RobotMPU_Init(&m,12000);
  for(t=12000;t<12400 && !pending_buffer;t+=10) {tick=t;RobotMPU_Poll(&m,t,1);}
  started=t-10;tick=started+10;complete();HAL_I2C_ErrorCallback(&hi2c2);
  tick+=1;RobotMPU_Poll(&m,tick,1);
  assert(!m.errors && m.imu.valid && m.imu.sample_ms==started+10);
  /* A read started while moving must not count as a stationary calibration
   * sample, even if foreground says stationary by the time it completes. */
  tick+=1;complete();RobotMPU_Poll(&m,tick,1);
  assert(m.imu.samples>0);
  tick+=10;RobotMPU_Poll(&m,tick,0);assert(pending_buffer);
  tick+=2;complete();RobotMPU_Poll(&m,tick,1);
  assert(m.imu.samples==0);
  (void)HAL_I2C_DeInit(&hi2c2);
  /* Deadlines and completion timestamps survive the millisecond wrap. */
  RobotMPU_Init(&m,UINT32_MAX-150U);
  for(unsigned i=0;i<55;++i) poll(&m,(uint32_t)(UINT32_MAX-150U+i*10U));
  assert(m.imu.valid && !m.errors);
  puts("PASS: MPU async bulk reads, stable buffer, 68/69 detection, calibration, timeout/error/backoff");
  return 0;
}

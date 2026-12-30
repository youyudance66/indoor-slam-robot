/* Register configuration follows TspRosCar/Icode/mpu6050.c; bounded HAL
 * transport, address detection and state machine are specific to this board.
 * No InvenSense DMP binary/driver is linked. See docs/REFERENCE_NOTES.md. */
#include "robot_mpu.h"
#include "robot_config.h"
#include "i2c.h"
#include <string.h>
enum {MPU_PROBE,MPU_RESET,MPU_WAIT_RESET,MPU_CONFIGURE,MPU_RUN};
enum {RX_WAIT,RX_OK,RX_ERROR,RX_TIMEOUT};
static RobotMPU *active_mpu;
void RobotMPU_Init(RobotMPU *m,uint32_t now)
{memset(m,0,sizeof(*m));m->address=0x68;m->next_ms=now;RobotIMU_Init(&m->imu);active_mpu=m;}
static int read_reg(RobotMPU *m,uint8_t reg,uint8_t *p,uint16_t n)
{
  /* F1 HAL has an internal 25ms BUSY wait independent of caller timeout.
   * Skip it on a stuck bus. Each failed transaction is retried after 1s. */
  if(__HAL_I2C_GET_FLAG(&hi2c2,I2C_FLAG_BUSY)) return 0;
  return HAL_I2C_Mem_Read(&hi2c2,(uint16_t)m->address<<1,reg,I2C_MEMADD_SIZE_8BIT,p,n,3)==HAL_OK;
}
static int write_reg(RobotMPU *m,uint8_t reg,uint8_t value)
{
  if(__HAL_I2C_GET_FLAG(&hi2c2,I2C_FLAG_BUSY)) return 0;
  return HAL_I2C_Mem_Write(&hi2c2,(uint16_t)m->address<<1,reg,I2C_MEMADD_SIZE_8BIT,&value,1,3)==HAL_OK;
}
// 出错时撤销当前 I2C 事务、标记 IMU 无效并延后重新探测；不要把旧样本当新数据使用。
static void failed(RobotMPU *m,uint32_t now)
{
  m->rx_pending=0;m->rx_result=RX_WAIT;
  /* HAL DeInit changes its state before MspDeInit can quiesce IRQs. Mask
   * this peripheral first so a pending RXNE cannot re-enter that window. */
  HAL_NVIC_DisableIRQ(I2C2_EV_IRQn);HAL_NVIC_DisableIRQ(I2C2_ER_IRQn);
  __HAL_I2C_DISABLE_IT(&hi2c2,I2C_IT_EVT|I2C_IT_BUF|I2C_IT_ERR);
  ++m->errors;m->imu.valid=0;m->phase=MPU_PROBE;m->who=0;
  RobotIMU_Recalibrate(&m->imu);
  m->address=0x68;m->next_ms=now+1000U;
  /* Reset peripheral state after HAL timeout; a physically shorted bus stays
   * unavailable, while wheel-only operation remains possible. */
  (void)HAL_I2C_DeInit(&hi2c2);(void)HAL_I2C_Init(&hi2c2);
}
// I2C 回调只发布收包结果与完成时刻。前台确认结果后，才读取缓冲并计算姿态。
static void completed(I2C_HandleTypeDef *i2c,uint8_t result)
{
  RobotMPU *m=active_mpu;
  if(i2c!=&hi2c2 || !m || !m->rx_pending || m->rx_result!=RX_WAIT) return;
  m->completed_ms=HAL_GetTick();
  __DMB(); /* Publish the HAL-written buffer and timestamp before the result. */
  m->rx_result=result;
}
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *i2c) {completed(i2c,RX_OK);}
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *i2c) {completed(i2c,RX_ERROR);}
// 前台推进探测、配置和读数状态。正常读数通过 I2C 中断读取 0x3B 起的 14 字节，完成时记录时间。
void RobotMPU_Poll(RobotMPU *m,uint32_t now,int stationary)
{
#if ROBOT_IMU_ENABLED
  if(m->rx_pending) {
    /* Completion and timeout claim ownership atomically. Never recover the
     * peripheral or wait for an I2C flag while globally masking interrupts. */
    uint32_t key=__get_PRIMASK();__disable_irq();__DMB();
    uint8_t result=m->rx_result;
    if(result==RX_WAIT && (uint32_t)(now-m->last_attempt_ms)>=10U) result=RX_TIMEOUT;
    if(result!=RX_WAIT) m->rx_pending=0;
    uint32_t sample_ms=m->completed_ms;
    __DMB();__set_PRIMASK(key);
    if(result==RX_WAIT) return;
    if(result!=RX_OK) {failed(m,now);return;}
    RobotIMU_Update(&m->imu,m->raw,m->who,sample_ms,stationary && m->sample_stationary);
  }
  if((int32_t)(now-m->next_ms)<0) return;
  // 先读 WHO_AM_I 识别器件；0x68 和 0x69 是 I2C 地址，器件识别值是寄存器返回内容。
  if(m->phase==MPU_PROBE) {
    uint8_t who=0;
    if(read_reg(m,0x75,&who,1) && (who==0x68 || who==0x70)) {m->who=who;m->phase=MPU_RESET;}
    else if(m->address==0x68) m->address=0x69;
    else failed(m,now);
  } else if(m->phase==MPU_RESET) {
    if(!write_reg(m,0x6b,0x80)) {failed(m,now);return;}
    m->phase=MPU_WAIT_RESET;m->next_ms=now+100U;
  } else if(m->phase==MPU_WAIT_RESET) {m->config_step=0;m->phase=MPU_CONFIGURE;}
  else if(m->phase==MPU_CONFIGURE) {
    /* PLL X gyro, all axes, DLPF42Hz, ODR100Hz, +/-500dps, +/-2g.
     * 6500 ACCEL_CONFIG2 DLPF41Hz; register 0x1D is reserved on 6050. */
    // 逐项设置电源、带宽、采样率和量程；不同芯片只写其支持的寄存器。
    static const uint8_t regs[]={0x6b,0x6c,0x1a,0x19,0x1b,0x1c,0x1d};
    static const uint8_t vals[]={1,0,3,9,8,0,3};
    if(!write_reg(m,regs[m->config_step],vals[m->config_step])) {failed(m,now);return;}
    if(++m->config_step>=(m->who==0x70 ? 7:6)) {m->phase=MPU_RUN;m->next_ms=now+10U;}
  } else {
    /* The blocking F1 bulk read masks all IRQs while waiting for its last
     * bytes. At 100kHz that can exceed a 115200-baud UART byte interval. */
    if(__HAL_I2C_GET_FLAG(&hi2c2,I2C_FLAG_BUSY)) {failed(m,now);return;}
    m->next_ms=now+10U;m->last_attempt_ms=now;
    m->sample_stationary=(uint8_t)(stationary!=0);m->rx_result=RX_WAIT;
    m->rx_pending=1; /* A completion may preempt before HAL returns. */
    // 让 HAL 异步填充持久缓冲，避免正常采样长时间占着处理器等待 I2C。
    if(HAL_I2C_Mem_Read_IT(&hi2c2,(uint16_t)m->address<<1,0x3b,I2C_MEMADD_SIZE_8BIT,m->raw,sizeof(m->raw))!=HAL_OK)
      failed(m,now);
  }
#else
  (void)m;(void)now;(void)stationary;
  /* Keep the transport referenced in disabled builds without executing it. */
  (void)read_reg;(void)write_reg;(void)failed;
#endif
}

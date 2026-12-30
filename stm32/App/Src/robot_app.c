#include "robot_app.h"
#include "robot_core.h"
#include "robot_config.h"
#include "robot_protocol.h"
#include "robot_mpu.h"
#include "byte_ring.h"
#include "board_test.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include <math.h>
#include <limits.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

/* Interrupt ownership: USART1 priority 0, TIM1_UP priority 1, SysTick 15.
 * Core belongs to TIM1 IRQ; main accesses are protected by short critical
 * sections. No parsing, printing, ADC polling or I2C transaction in TIM1 IRQ. */
static RobotCore core;
static RobotMPU mpu;
static uint32_t gateway_session;
static uint16_t gateway_sequence;
static uint8_t gateway_have_sequence;
static RobotParser parser;
static ByteRing rx_ring;
static uint8_t rx_byte;
static volatile uint8_t started,rx_armed;
static volatile uint32_t rx_overflow,uart_errors;
static volatile uint32_t uart_last_error;
static uint32_t reported_uart_errors,last_uart_log_ms;
static uint32_t seen_overflow,tx_drops,last_report_ms,last_battery_ms;
static volatile uint32_t timing_overruns;
static volatile uint32_t max_control_cycles;
static int8_t previous_left_direction,previous_right_direction;
static float applied_left_duty,applied_right_duty;
static IWDG_HandleTypeDef watchdog;
#define TX_SLOTS 8U
typedef struct { uint8_t bytes[ROBOT_MAX_FRAME]; uint16_t length; } TxPacket;
static TxPacket tx_queue[TX_SLOTS];
static volatile uint8_t tx_head,tx_tail,tx_busy;
static uint32_t tx_started_ms;

// 在前台读写控制核心时使用短临界区。保存并恢复 PRIMASK，以免意外打开调用者已经屏蔽的中断。
static uint32_t lock(void) { uint32_t saved=__get_PRIMASK(); __disable_irq(); __DMB(); return saved; }
static void unlock(uint32_t saved) { __DMB(); __set_PRIMASK(saved); }
static uint16_t u16sat(uint32_t v) { return v>65535U ? 65535U : (uint16_t)v; }
static int32_t i32sat(float v)
{
  if (!isfinite(v)) return 0;
  if (v>=2147483520.0f) return INT32_MAX;
  if (v<=-2147483648.0f) return INT32_MIN;
  return (int32_t)lroundf(v);
}
static int16_t i16sat(float v)
{ return v>32767.0f ? 32767 : v<-32768.0f ? -32768 : (int16_t)lroundf(v); }
static int32_t counts_sat(int64_t v)
{ return v>INT32_MAX ? INT32_MAX : v<INT32_MIN ? INT32_MIN : (int32_t)v; }

// STBY 硬接 3.3 V；软件停车靠关闭 TIM3 通道、清 CCR 和方向输出，不能通过 PB5 断开驱动。
void RobotBoard_EmergencyStop(void)
{
  applied_left_duty=applied_right_duty=0;
  /* STBY is wired high on the reference PCB: software cannot switch it off. */
  if (RCC->APB1ENR & RCC_APB1ENR_TIM3EN)
  {
    TIM3->CCER &= ~(TIM_CCER_CC1E|TIM_CCER_CC3E);
    TIM3->CCR1=0; TIM3->CCR3=0;
  }
  if (RCC->APB2ENR & RCC_APB2ENR_IOPAEN)
    GPIOA->BRR=GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_7;
}
// 占空比的符号表示车体逻辑方向，电气反向另行换算。换向时先关闭本轮输出并留一个中性控制周期。
static float drive_one(int left,float duty,int8_t *previous)
{
  uint32_t enable=left ? TIM_CCER_CC3E : TIM_CCER_CC1E;
  uint16_t in1=left ? GPIO_PIN_5 : GPIO_PIN_4;
  uint16_t in2=left ? GPIO_PIN_7 : GPIO_PIN_3;
  uint32_t channel=left ? TIM_CHANNEL_3 : TIM_CHANNEL_1;
  int8_t direction=duty>0.0005f ? 1 : duty<-0.0005f ? -1 : 0;
  if (direction==0 || (*previous!=0 && direction!=*previous))
  {
    /* Disable the channel BEFORE changing polarity; preload cannot leave an
     * old pulse driving the new direction. One 10ms interval is neutral. */
    TIM3->CCER &= ~enable;
    __HAL_TIM_SET_COMPARE(&htim3,channel,0);
    HAL_GPIO_WritePin(GPIOA,in1|in2,GPIO_PIN_RESET);
    *previous=0;
    return 0;
  }
  uint32_t compare=(uint32_t)lroundf(fabsf(duty)*3600.0f);
  if (compare>3600U) compare=3600U;
  int8_t electrical_direction=(int8_t)(direction*(left ? ROBOT_LEFT_MOTOR_SIGN : ROBOT_RIGHT_MOTOR_SIGN));
  HAL_GPIO_WritePin(GPIOA,electrical_direction>0 ? in2 : in1,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA,electrical_direction>0 ? in1 : in2,GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(&htim3,channel,compare);
  TIM3->CCER |= enable;
  *previous=direction;
  return duty;
}
// 控制核心只给出有符号的占空比；在这一层才把它拆成方向引脚和定时器比较值。
static void apply_motors(void)
{
  if (!core.enabled || core.faults || core.timed_out)
  {
    RobotBoard_EmergencyStop();
    previous_left_direction=previous_right_direction=0;
    return;
  }
  applied_left_duty=drive_one(1,core.duty_left,&previous_left_direction);
  applied_right_duty=drive_one(0,core.duty_right,&previous_right_direction);
}

// 主循环先把完整二进制帧排队，随后由 USART 中断发送；队列满则计数，控制中断不等待串口。
static int send_frame(uint8_t command,const uint8_t *data,uint8_t length)
{
  if ((uint8_t)(tx_head-tx_tail)>=TX_SLOTS) { ++tx_drops; return 0; }
  TxPacket *packet=&tx_queue[tx_head & (TX_SLOTS-1U)];
  size_t size=RobotFrame_Encode(command,data,length,packet->bytes,sizeof(packet->bytes));
  if (!size) { ++tx_drops; return 0; }
  packet->length=(uint16_t)size;
  __DMB(); ++tx_head;
  return 1;
}
// HAL 异步发送期间，当前帧的缓冲区要保持有效。发送完成后再处理队首下一帧。
static void tx_service(uint32_t now)
{
  uint32_t key=lock();
  if (tx_busy && (uint32_t)(now-tx_started_ms)>100U)
  {
    (void)HAL_UART_AbortTransmit(&huart1);
    tx_busy=0; ++tx_tail; ++tx_drops;
  }
  if (!tx_busy && tx_head!=tx_tail)
  {
    TxPacket *p=&tx_queue[tx_tail & (TX_SLOTS-1U)];
    tx_busy=1; tx_started_ms=now;
    if (HAL_UART_Transmit_IT(&huart1,p->bytes,p->length)!=HAL_OK)
    { tx_busy=0; ++tx_tail; ++tx_drops; }
  }
  unlock(key);
}
// 先在短临界区内取得控制状态的一致副本，随后在前台填遥测帧，避免编码时长时间屏蔽中断。
static void send_status(uint32_t now)
{
  RobotCore r;
  uint32_t key=lock(); r=core;
  float applied_left=applied_left_duty,applied_right=applied_right_duty;
  unlock(key);
  uint8_t p[60]={0};
  uint16_t flags=(r.configured ? 1U:0U) | (r.enabled ? 2U:0U) |
    ((r.faults & ROBOT_FAULT_ESTOP) ? 4U:0U) | (r.timed_out ? 8U:0U) |
    (r.battery_valid ? 16U:0U) | (r.battery_warning ? 32U:0U) |
    ((fabsf(r.speed_left)>0.01f || fabsf(r.speed_right)>0.01f) ? 64U:0U);
  Robot_PutU32(p,now); Robot_PutU16(p+4,flags); Robot_PutU16(p+6,r.faults);
  Robot_PutU16(p+8,(uint16_t)i16sat(r.speed_left*1000));
  Robot_PutU16(p+10,(uint16_t)i16sat(r.speed_right*1000));
  Robot_PutU16(p+12,(uint16_t)i16sat(r.target_left*1000));
  Robot_PutU16(p+14,(uint16_t)i16sat(r.target_right*1000));
  float millimeters_per_count=r.configured ?
    3141.59265358979f*r.config.wheel_diameter_m/(float)r.config.counts_per_rev : 0.0f;
  Robot_PutU32(p+16,(uint32_t)i32sat((float)r.total_left*millimeters_per_count));
  Robot_PutU32(p+20,(uint32_t)i32sat((float)r.total_right*millimeters_per_count));
  Robot_PutU32(p+24,(uint32_t)i32sat(r.x_m*1000));
  Robot_PutU32(p+28,(uint32_t)i32sat(r.y_m*1000));
  Robot_PutU32(p+32,(uint32_t)i32sat(r.yaw_rad*1000));
  Robot_PutU16(p+36,r.battery_valid ? r.battery_mv : 0xffffU);
  Robot_PutU16(p+38,(uint16_t)i16sat(applied_left*1000));
  Robot_PutU16(p+40,(uint16_t)i16sat(applied_right*1000));
  Robot_PutU32(p+42,(uint32_t)counts_sat(r.total_left));
  Robot_PutU32(p+46,(uint32_t)counts_sat(r.total_right));
  Robot_PutU16(p+50,u16sat(rx_overflow)); Robot_PutU16(p+52,u16sat(uart_errors));
  Robot_PutU16(p+54,u16sat(parser.bad_checksum)); Robot_PutU16(p+56,u16sat(tx_drops));
  Robot_PutU16(p+58,u16sat(timing_overruns));
  (void)send_frame(MSG_STATUS,p,sizeof(p));
}
// 上位机用这一帧读取协议版本、轮径、编码器分辨率和控制周期等固定参数。
static void send_info(void)
{
  uint8_t p[36]={ROBOT_PROTOCOL_VERSION,1}; /* board profile 1=original TB6612 */
  Robot_PutU32(p+2,ROBOT_ENCODER_CPR);
  Robot_PutU32(p+6,(uint32_t)lroundf(ROBOT_WHEEL_DIAMETER_M*1000000));
  Robot_PutU32(p+10,(uint32_t)lroundf(ROBOT_TRACK_WIDTH_M*1000000));
  Robot_PutU16(p+14,ROBOT_COMMAND_TIMEOUT_MS); Robot_PutU16(p+16,ROBOT_CONTROL_PERIOD_MS);
  Robot_PutU32(p+18,20000U); Robot_PutU16(p+22,(uint16_t)lroundf(ROBOT_MAX_LINEAR_MPS*1000));
  Robot_PutU16(p+24,ROBOT_BATTERY_WARN_MV); Robot_PutU16(p+26,ROBOT_BATTERY_STOP_MV);
  Robot_PutU32(p+28,0x00010109U); Robot_PutU32(p+32,max_control_cycles);
  (void)send_frame(MSG_INFO,p,sizeof(p));
}
static int gyro_available(uint32_t now)
{
  return RobotIMU_Fresh(&mpu.imu,now) && mpu.imu.calibrated &&
    fabsf(mpu.imu.roll)<0.5f && fabsf(mpu.imu.pitch)<0.5f;
}
// 姿态、角速度、加速度和有效标志一起打包；接收端可以区分传感器有读数与零偏已经校准。
static void send_imu(uint32_t now)
{
  uint8_t p[40]={0};RobotIMU *s=&mpu.imu;
  uint32_t key=lock();int requested=core.gyro_weight>0,active=core.fusion_active;unlock(key);
  uint16_t flags=(mpu.who?1U:0U)|(RobotIMU_Fresh(s,now)?2U:0U)|(s->calibrated?4U:0U)|
    ((mpu.who && !s->calibrated)?8U:0U)|(requested?16U:0U)|(active?32U:0U);
  Robot_PutU32(p,s->sample_ms);Robot_PutU16(p+4,flags);p[6]=mpu.who;p[7]=mpu.who?mpu.address:0;
  for(unsigned i=0;i<3;++i) {
    Robot_PutU16(p+8+2*i,(uint16_t)i16sat(s->accel[i]*(1000.0f/9.80665f)));
    Robot_PutU16(p+14+2*i,(uint16_t)i16sat(s->gyro[i]*1000));
  }
  Robot_PutU32(p+20,(uint32_t)i32sat(s->roll*1000));
  Robot_PutU32(p+24,(uint32_t)i32sat(s->pitch*1000));
  Robot_PutU32(p+28,(uint32_t)i32sat(s->yaw*1000));
  Robot_PutU16(p+32,(uint16_t)i16sat(s->temperature_c*100));Robot_PutU16(p+34,s->samples);
  Robot_PutU16(p+36,u16sat(mpu.errors));Robot_PutU16(p+38,s->valid?u16sat(now-s->sample_ms):0xffffU);
  (void)send_frame(MSG_IMU,p,sizeof(p));
}
// 0x84 使用最近一次控制采样的时间，不用主循环发送时刻。ESP32 用本帧构建 /odom。
static void send_motion(void)
{
  uint32_t key=lock();RobotCore r=core;unlock(key);
  uint8_t p[24]={0};Robot_PutU32(p,r.last_tick_ms);
  Robot_PutU32(p+4,(uint32_t)i32sat(r.x_m*1000));Robot_PutU32(p+8,(uint32_t)i32sat(r.y_m*1000));
  Robot_PutU32(p+12,(uint32_t)i32sat(r.yaw_rad*1000));
  Robot_PutU16(p+16,(uint16_t)i16sat(r.linear_mps*1000));Robot_PutU16(p+18,(uint16_t)i16sat(r.angular_radps*1000));
  Robot_PutU16(p+20,(gyro_available(HAL_GetTick())?1U:0U)|(r.gyro_weight>0?2U:0U)|
    (r.fusion_active?4U:0U)|(r.enabled?8U:0U));
  (void)send_frame(MSG_MOTION,p,sizeof(p));
}
// 串口解析器只负责交付合法帧。指令处理仍须按命令检查载荷长度、参数和底板允许的状态。
static void command(void *context,uint8_t cmd,const uint8_t *p,uint8_t length)
{
  (void)context;
  uint8_t reply=REPLY_OK;
  uint32_t now=HAL_GetTick(),key;
  switch(cmd)
  {
    case CMD_VELOCITY:
      if (length!=4) { reply=REPLY_LENGTH; break; }
      {
        float v=(float)Robot_GetI16(p)/1000.0f,w=(float)Robot_GetI16(p+2)/1000.0f;
        key=lock();
        if(gateway_session && (v!=0 || w!=0)) reply=REPLY_LOCKED;
        else if (fabsf(v)>core.config.max_linear_mps || fabsf(w)>core.config.max_angular_radps) reply=REPLY_VALUE;
        else if (!RobotCore_SetVelocity(&core,v,w,now)) reply=REPLY_LOCKED;
        if (v==0 && w==0) apply_motors();
        unlock(key);
      }
      break;
    case CMD_QUERY:
      if (length) reply=REPLY_LENGTH; else send_status(now);
      break;
    case CMD_INFO:
      if (length) reply=REPLY_LENGTH; else send_info();
      break;
    case CMD_IMU:
      if(length) reply=REPLY_LENGTH;else {send_imu(now);send_motion();}
      break;
    case CMD_IMU_CONFIG:
      if(length!=1) {reply=REPLY_LENGTH;break;}
      if(p[0]>2) {reply=REPLY_VALUE;break;}
      key=lock();
      if(core.enabled || fabsf(core.speed_left)>0.02f || fabsf(core.speed_right)>0.02f) reply=REPLY_LOCKED;
      else if(p[0]==0) {RobotIMU_Recalibrate(&mpu.imu);RobotCore_SetGyro(&core,0,now,0);}
      else if(p[0]==1) core.gyro_weight=0;
      else if(!gyro_available(now)) reply=REPLY_LOCKED;
      else core.gyro_weight=ROBOT_IMU_GYRO_WEIGHT;
      unlock(key);
      break;
    // 打开网关的新控制会话时，旧会话的速度序号不能沿用。
    case CMD_GATEWAY_SESSION:
      if(length!=4) {reply=REPLY_LENGTH;break;}
      key=lock();
      if(core.enabled || fabsf(core.speed_left)>0.02f || fabsf(core.speed_right)>0.02f) reply=REPLY_LOCKED;
      else {
        uint32_t session=(uint32_t)Robot_GetI32(p);
        if(session && session==gateway_session) reply=REPLY_VALUE;
        else {gateway_session=session;gateway_have_sequence=0;RobotCore_Stop(&core);apply_motors();}
      }
      unlock(key);
      break;
    // 0x09 先检查会话、序号和底板时钟下的剩余有效期；仅成功接收的速度才推进序号。
    case CMD_GATEWAY_VELOCITY:
      if(length!=14) {reply=REPLY_LENGTH;break;}
      {
        uint16_t sequence=Robot_GetU16(p+4),step=(uint16_t)(sequence-gateway_sequence);
        uint32_t lease=(uint32_t)Robot_GetI32(p+6)-now;
        if(!gateway_session || (uint32_t)Robot_GetI32(p)!=gateway_session) {reply=REPLY_LOCKED;break;}
        if((gateway_have_sequence && (!step || step>=32768U)) || !lease || lease>ROBOT_COMMAND_TIMEOUT_MS)
        {reply=REPLY_VALUE;break;}
        float v=(float)Robot_GetI16(p+10)/1000.0f,w=(float)Robot_GetI16(p+12)/1000.0f;
        key=lock();
        if(fabsf(v)>core.config.max_linear_mps || fabsf(w)>core.config.max_angular_radps) reply=REPLY_VALUE;
        else if(!RobotCore_SetVelocityLease(&core,v,w,now,lease)) reply=REPLY_LOCKED;
        else {gateway_sequence=sequence;gateway_have_sequence=1;}
        if(v==0 && w==0) apply_motors();
        unlock(key);
      }
      break;
    case CMD_PERIPHERAL:
      if (length!=2) { reply=REPLY_LENGTH; break; }
      key=lock();
      if (p[0]==1) {
        if (p[1]>1) reply=REPLY_VALUE;
        else if (!RobotCore_Enable(&core,p[1])) reply=REPLY_LOCKED;
        if (p[1]==0) apply_motors();
      } else if (p[0]==2 || p[0]==3) {
        if (p[1]!=0xa5) reply=REPLY_VALUE;
        else if (!(p[0]==2 ? RobotCore_ClearFaults(&core) : RobotCore_ResetOdometry(&core))) reply=REPLY_LOCKED;
      } else reply=REPLY_UNSUPPORTED;
      unlock(key);
      break;
    case CMD_ESTOP:
      if (length) { reply=REPLY_LENGTH; break; }
      key=lock(); RobotCore_LatchFault(&core,ROBOT_FAULT_ESTOP); apply_motors(); unlock(key);
      break;
    case CMD_PID:
      if (length!=13) { reply=REPLY_LENGTH; break; }
      key=lock();
      if (core.enabled) reply=REPLY_LOCKED;
      else if (!RobotCore_SetPID(&core,p[0],(float)Robot_GetI32(p+1)/1000.0f,
          (float)Robot_GetI32(p+5)/1000.0f,(float)Robot_GetI32(p+9)/1000.0f)) reply=REPLY_VALUE;
      unlock(key);
      break;
    default: reply=REPLY_UNSUPPORTED; break;
  }
  uint8_t ack[]={cmd,reply}; (void)send_frame(MSG_ACK,ack,sizeof(ack));
}
int RobotApp_Logf(const char *format,...)
{
  char buffer[128];
  va_list args; va_start(args,format);
  int n=vsnprintf(buffer,sizeof(buffer),format,args); va_end(args);
  if (n<0) return -1;
  size_t length=(size_t)n<sizeof(buffer) ? (size_t)n : sizeof(buffer)-1U;
  for (size_t offset=0;offset<length;offset+=ROBOT_MAX_PAYLOAD)
  {
    uint8_t chunk=(uint8_t)(length-offset>ROBOT_MAX_PAYLOAD ? ROBOT_MAX_PAYLOAD : length-offset);
    if (!send_frame(MSG_LOG,(const uint8_t *)buffer+offset,chunk)) return -1;
  }
  return (int)length;
}
// 前台取 8 次 ADC 值求平均，经参考电压、分压比和校准系数折算成电池毫伏值。
static int battery_sample(uint16_t *mv)
{
#if ROBOT_BATTERY_ADC_ENABLED
  uint32_t sum=0;
  for (unsigned i=0;i<8;++i)
  {
    if (HAL_ADC_Start(&hadc1)!=HAL_OK) return 0;
    if (HAL_ADC_PollForConversion(&hadc1,2)!=HAL_OK) { (void)HAL_ADC_Stop(&hadc1); return 0; }
    uint32_t raw=HAL_ADC_GetValue(&hadc1);
    (void)HAL_ADC_Stop(&hadc1);
    if (raw==0 || raw>=4090U) return 0;
    sum+=raw;
  }
  float value=(float)sum/8.0f/4095.0f*(float)ROBOT_BATTERY_VDDA_MV*
    (float)ROBOT_BATTERY_DIVIDER_NUM/(float)ROBOT_BATTERY_DIVIDER_DEN*ROBOT_BATTERY_CALIBRATION;
  if (value<=0 || value>=65535.0f) return 0;
  *mv=(uint16_t)lroundf(value);
  return 1;
#else
  (void)mv; return 0;
#endif
}
// 先让电机输出保持停车，再建立串口、编码器和控制状态，最后启动周期控制中断。
HAL_StatusTypeDef RobotApp_Init(void)
{
  RobotBoard_EmergencyStop();
  RobotConfig cfg={0};
  cfg.hardware_confirmed=ROBOT_HW_CONFIRMED;
  cfg.wheel_diameter_m=ROBOT_WHEEL_DIAMETER_M; cfg.track_width_m=ROBOT_TRACK_WIDTH_M;
  cfg.counts_per_rev=ROBOT_ENCODER_CPR;
  cfg.left_encoder_sign=ROBOT_LEFT_ENCODER_SIGN; cfg.right_encoder_sign=ROBOT_RIGHT_ENCODER_SIGN;
  cfg.max_linear_mps=ROBOT_MAX_LINEAR_MPS; cfg.max_angular_radps=ROBOT_MAX_ANGULAR_RADPS;
  cfg.max_wheel_mps=ROBOT_MAX_WHEEL_MPS; cfg.acceleration_mps2=ROBOT_ACCEL_MPS2;
  cfg.max_duty=ROBOT_MAX_DUTY; cfg.filter_alpha=ROBOT_SPEED_FILTER_ALPHA;
  cfg.kp=ROBOT_PID_KP; cfg.ki=ROBOT_PID_KI; cfg.kd=ROBOT_PID_KD; cfg.integral_limit=ROBOT_PID_INTEGRAL_LIMIT;
  cfg.battery_required=ROBOT_BATTERY_REQUIRED;
  cfg.battery_warn_mv=ROBOT_BATTERY_WARN_MV; cfg.battery_stop_mv=ROBOT_BATTERY_STOP_MV;
  cfg.battery_hysteresis_mv=ROBOT_BATTERY_HYSTERESIS_MV;
  uint32_t now=HAL_GetTick();
  RobotCore_Init(&core,&cfg,now);
  /* Apply the trial gain before the UART or drive timer can accept motion. */
  if (!RobotCore_SetPID(&core,1U,ROBOT_PID_RIGHT_KP,cfg.ki,cfg.kd)) return HAL_ERROR;
  RobotMPU_Init(&mpu,now);
  RobotParser_Init(&parser,command,NULL);
  if (Board_TestStart()!=HAL_OK) return HAL_ERROR;
  RobotBoard_EmergencyStop();
  uint16_t mv=0;
  int valid=HAL_ADCEx_Calibration_Start(&hadc1)==HAL_OK && battery_sample(&mv);
  RobotCore_BatterySample(&core,valid,mv,HAL_GetTick());
  CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT=0; DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
#if ROBOT_IWDG_ENABLED
  __HAL_DBGMCU_FREEZE_IWDG();
  watchdog.Instance=IWDG; watchdog.Init.Prescaler=IWDG_PRESCALER_64;
  watchdog.Init.Reload=1249; /* nominal ~2s at 40kHz LSI; not a precision timer */
  if (HAL_IWDG_Init(&watchdog)!=HAL_OK) return HAL_ERROR;
#endif
  core.last_tick_ms=core.last_foreground_ms=HAL_GetTick();
  started=1; /* ready before RX IRQ can deliver the first byte */
  rx_armed=HAL_UART_Receive_IT(&huart1,&rx_byte,1)==HAL_OK;
  if (!rx_armed) return HAL_ERROR;
  /* HAL base init generates UG and leaves UIF set. Discard that synthetic
   * event so the first control callback occurs after a complete 10ms period. */
  __HAL_TIM_SET_COUNTER(&htim1,0);
  __HAL_TIM_CLEAR_FLAG(&htim1,TIM_FLAG_UPDATE);
  if (HAL_TIM_Base_Start_IT(&htim1)!=HAL_OK) return HAL_ERROR;
  last_report_ms=last_battery_ms=HAL_GetTick();
  (void)RobotApp_Logf("STM32 base 1.1; disarmed; AA55; ESP gateway/IMU");
  return HAL_OK;
}
// 前台处理帧解析、外设采样和遥测；每轮限制串口解析字节数，给其他任务留出执行时间。
void RobotApp_Poll(void)
{
  uint32_t now=HAL_GetTick(),key=lock();
  RobotCore_ForegroundAlive(&core,now);
  // 接收缓冲溢出后帧边界不再可信，丢弃已缓存字节并锁存故障。
  if (rx_overflow!=seen_overflow)
  {
    seen_overflow=rx_overflow; ByteRing_Clear(&rx_ring); parser.used=0;
    RobotCore_LatchFault(&core,ROBOT_FAULT_RX_OVERFLOW); apply_motors();
  }
  unlock(key);
  uint8_t byte;
  for (unsigned budget=0;budget<128 && ByteRing_Pop(&rx_ring,&byte);++budget)
    RobotParser_Feed(&parser,byte,now);
  RobotParser_Expire(&parser,now);
  if (!rx_armed) {
    key=lock();
    if (huart1.RxState==HAL_UART_STATE_READY) rx_armed=HAL_UART_Receive_IT(&huart1,&rx_byte,1)==HAL_OK;
    unlock(key);
  }
  /* HAL recovery clears ErrorCode. Report the ISR snapshot from main only;
   * coalesce bursts so diagnostics cannot flood the binary TX queue. */
  if (uart_errors!=reported_uart_errors && (uint32_t)(now-last_uart_log_ms)>=1000U) {
    key=lock();uint32_t errors=uart_errors,flags=uart_last_error;unlock(key);
    last_uart_log_ms=now;
    if (RobotApp_Logf("UART RX n=%lu flags=0x%02lX",(unsigned long)errors,(unsigned long)flags)>=0)
      reported_uart_errors=errors;
  }
  tx_service(now);
  key=lock();
  // 只有未使能、轮速足够低且编码器未出现新增计数，才把当前状态作为 IMU 校准候选。
  int stationary=!core.enabled && fabsf(core.speed_left)<0.01f && fabsf(core.speed_right)<0.01f &&
    (uint16_t)__HAL_TIM_GET_COUNTER(&htim4)==core.previous_left &&
    (uint16_t)__HAL_TIM_GET_COUNTER(&htim2)==core.previous_right;
  unlock(key);
  RobotMPU_Poll(&mpu,HAL_GetTick(),stationary);
  key=lock();RobotCore_SetGyro(&core,mpu.imu.gyro[2],mpu.imu.sample_ms,gyro_available(HAL_GetTick()));unlock(key);
  // ADC 采样在前台每 100 ms 进行；只在提交结果与更新输出时进入临界区。
  if ((uint32_t)(now-last_battery_ms)>=100U)
  {
    uint16_t mv=0; int valid=battery_sample(&mv);
    key=lock(); RobotCore_BatterySample(&core,valid,mv,HAL_GetTick());
    if (core.faults) apply_motors();
    unlock(key);
    last_battery_ms=now;
  }
  now=HAL_GetTick();
  if ((uint32_t)(now-last_report_ms)>=ROBOT_TELEMETRY_PERIOD_MS)
  {
    send_status(now);send_motion();send_imu(now);last_report_ms=now;
    key=lock(); uint16_t faults=core.faults; unlock(key);
    /* U9 green is wired to charger STAT, not PB12/LED_G. Keep that spare
     * net high; use red for faults and blue for healthy (ARM is in STATUS). */
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14,GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB,faults ? GPIO_PIN_13 : GPIO_PIN_14,GPIO_PIN_RESET);
  }
  tx_service(HAL_GetTick());
#if ROBOT_IWDG_ENABLED
  (void)HAL_IWDG_Refresh(&watchdog);
#endif
}
// TIM1 每 10 ms 读双轮编码器、更新控制和 PWM。这里不做 ADC 轮询、I2C 事务或串口打印。
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
  if (timer->Instance!=TIM1 || !started) return;
  uint32_t begin=DWT->CYCCNT,now=HAL_GetTick();
  if ((uint32_t)(now-core.last_tick_ms)>15U) { ++timing_overruns; RobotCore_LatchFault(&core,ROBOT_FAULT_TIMING); }
  RobotCore_Tick(&core,now,(uint16_t)__HAL_TIM_GET_COUNTER(&htim4),(uint16_t)__HAL_TIM_GET_COUNTER(&htim2));
  apply_motors();
  uint32_t cycles=DWT->CYCCNT-begin;
  if (cycles>max_control_cycles) max_control_cycles=cycles;
  if (cycles>SystemCoreClock/100U)
  { ++timing_overruns; RobotCore_LatchFault(&core,ROBOT_FAULT_TIMING); apply_motors(); }
}
// 一次中断只接收一个字节并放入环形缓冲；正常帧解析在前台，错误恢复交给错误回调。
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
  if (uart->Instance!=USART1 || !started) return;
  if (!ByteRing_Push(&rx_ring,rx_byte)) ++rx_overflow;
  /* RXNE+error reaches this callback before HAL calls ErrorCallback. A
   * rearm here would clear ErrorCode and hide ORE from that HAL path. */
  if (uart->ErrorCode!=HAL_UART_ERROR_NONE) {rx_armed=0;return;}
  rx_armed=HAL_UART_Receive_IT(&huart1,&rx_byte,1)==HAL_OK;
}
// 发送完成回调报告结果，前台推进发送队列，避免在回调里编码下一帧。
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
  if (uart->Instance==USART1 && tx_busy) { ++tx_tail; tx_busy=0; }
}
// 串口错误回调保留错误快照并尝试重新挂接接收；主循环负责汇报和未挂接时的补救。
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
  if (uart->Instance!=USART1 || !started) return;
  uart_last_error=uart->ErrorCode;
  ++uart_errors;
  (void)HAL_UART_AbortReceive(uart); /* preserve any active TX packet */
  rx_armed=HAL_UART_Receive_IT(&huart1,&rx_byte,1)==HAL_OK;
}

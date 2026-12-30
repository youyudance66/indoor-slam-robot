#include "robot_core.h"
#include "robot_config.h"
#include <math.h>
#include <string.h>
#define PI_F 3.14159265358979323846f

static int positive(float x) { return isfinite(x) && x>0.0f; }
static float slew(float current, float target, float amount)
{ return current + fminf(amount,fmaxf(-amount,target-current)); }
// 用模 65536 的差处理 16 位计数器跨零；单周期的真实增量必须小于半个计数范围。
int32_t RobotCore_EncoderDelta(uint16_t current, uint16_t previous)
{
  uint32_t d=(uint16_t)(current-previous);
  return d>=32768U ? (int32_t)d-65536 : (int32_t)d;
}
// 启动前检查几何、增益和速度范围，并确认该参数组合不会让单周期编码器差值产生回绕歧义。
static int valid_config(const RobotConfig *c)
{
  return c->hardware_confirmed && isfinite(c->wheel_diameter_m) && c->wheel_diameter_m>=0.005f && c->wheel_diameter_m<2.0f &&
    isfinite(c->track_width_m) && c->track_width_m>=0.01f && c->track_width_m<5.0f &&
    c->counts_per_rev>0 && c->counts_per_rev<=10000000U &&
    (c->left_encoder_sign==1 || c->left_encoder_sign==-1) &&
    (c->right_encoder_sign==1 || c->right_encoder_sign==-1) &&
    positive(c->max_linear_mps) && c->max_linear_mps<=0.8f &&
    positive(c->max_angular_radps) && c->max_angular_radps<=20.0f &&
    positive(c->max_wheel_mps) && c->max_wheel_mps<=5.0f &&
    positive(c->acceleration_mps2) && positive(c->max_duty) && c->max_duty<=1.0f &&
    positive(c->filter_alpha) && c->filter_alpha<=1.0f && positive(c->kp) && c->kp<=100.0f &&
    isfinite(c->ki) && c->ki>=0.0f && c->ki<=100.0f && isfinite(c->kd) && c->kd>=0.0f && c->kd<=10.0f && positive(c->integral_limit) &&
    c->max_wheel_mps*0.03f*(float)c->counts_per_rev/(3.14159265f*c->wheel_diameter_m)<32768.0f &&
    (!c->battery_required || (c->battery_stop_mv>0 && c->battery_warn_mv>c->battery_stop_mv &&
      (uint32_t)c->battery_warn_mv+c->battery_hysteresis_mv<65535U));
}
static void pid_reset(RobotCore *r)
{ RobotPID_Reset(&r->pid_left); RobotPID_Reset(&r->pid_right); }
#if ROBOT_START_ASSIST_ENABLED
static int assist_direction(float target)
{
  float magnitude=fabsf(target);
  if (magnitude<ROBOT_START_ASSIST_MIN_MPS || magnitude>ROBOT_START_ASSIST_MAX_MPS) return 0;
  return target>0 ? 1 : -1;
}
static int right_forward_boost_band(float target)
{
  return target>=ROBOT_START_ASSIST_RIGHT_FWD_MIN_MPS &&
         target<=ROBOT_START_ASSIST_RIGHT_FWD_MAX_MPS;
}
static void assist_arm(RobotStartAssist *assist, float target, int right_wheel, int turn_transfer)
{
  *assist=(RobotStartAssist){0};
  assist->direction=(int8_t)assist_direction(target);
  assist->right_forward_boost=(uint8_t)(right_wheel && right_forward_boost_band(target));
  assist->turn_transfer_eligible=(uint8_t)turn_transfer;
}
static void assist_observe_idle(RobotCore *r, uint32_t elapsed, int32_t dl, int32_t dr)
{
  if (r->faults || r->target_left!=0 || r->target_right!=0 || dl!=0 || dr!=0)
    r->assist_quiet_ms=0;
  else if (r->assist_quiet_ms<ROBOT_START_ASSIST_QUIET_MS)
    r->assist_quiet_ms=(uint16_t)(r->assist_quiet_ms+elapsed);
}
static void assist_cancel_transfer_on_change(RobotStartAssist *assist)
{
  if (!assist->turn_transfer_eligible) return;
  assist->turn_transfer_eligible=0;
  if (assist->transfer_ms) assist->direction=0;
}
static float assist_output(RobotStartAssist *assist, float target, float pid_duty, float previous_duty,
                           float filtered_speed, float raw_speed, int32_t delta, uint32_t elapsed, float max_duty)
{
  int dir=assist->direction;
  if (!dir) return pid_duty;
  uint32_t age=(uint32_t)assist->elapsed_ms+elapsed;
  if (age>=ROBOT_START_ASSIST_MAX_MS || dir!=assist_direction(target) ||
      delta*dir<0 || pid_duty*dir<=0) {
    assist->direction=0;
    return pid_duty;
  }
  assist->elapsed_ms=(uint16_t)age;
  const float ceiling=assist->turn60_boost ? ROBOT_START_ASSIST_TURN60_DUTY :
    (assist->right_forward_boost ? ROBOT_START_ASSIST_RIGHT_FWD_MAX_DUTY : ROBOT_START_ASSIST_MAX_DUTY);
  /* Use the faster of raw and filtered signed speed to release support promptly. */
  const float speed=assist->turn_transfer_eligible ? fmaxf(raw_speed*dir,filtered_speed*dir) : 0.0f;
  if (assist->turn_transfer_eligible && speed>=fabsf(target)) {
    assist->direction=0;
    return pid_duty;
  }
  if (!assist->transfer_ms && delta==0) {
    assist->move_ticks=assist->move_counts=0;
  } else if (!assist->transfer_ms) {
    uint32_t progress=(uint32_t)assist->move_counts+(uint32_t)(delta*dir);
    assist->move_counts=(uint8_t)(progress>=ROBOT_START_ASSIST_MOVE_COUNTS ? ROBOT_START_ASSIST_MOVE_COUNTS : progress);
    if (++assist->move_ticks>=ROBOT_START_ASSIST_MOVE_TICKS && assist->move_counts>=ROBOT_START_ASSIST_MOVE_COUNTS) {
      const float applied=fminf(fminf(max_duty,ceiling),previous_duty*dir);
      if (!assist->turn_transfer_eligible || applied<=pid_duty*dir) {
        assist->direction=0;
        return pid_duty;
      }
      assist->transfer_ms=(uint16_t)age;
      assist->transfer_duty=applied;
    }
  }
  if (assist->transfer_ms) {
    /* Close only the gap to the previously applied output. The PI runs normally
     * throughout; this offset can neither wind up nor outlive the original window. */
    const float time_weight=(float)(ROBOT_START_ASSIST_MAX_MS-age)/(float)(ROBOT_START_ASSIST_MAX_MS-assist->transfer_ms);
    const float speed_weight=fminf(1.0f,2.0f*(1.0f-speed/fabsf(target)));
    const float gap=fmaxf(0.0f,assist->transfer_duty-pid_duty*dir);
    return pid_duty+(float)dir*gap*time_weight*speed_weight;
  }
  float rise=(float)age/(float)ROBOT_START_ASSIST_RISE_MS;
  float fade=(float)(ROBOT_START_ASSIST_MAX_MS-age)/(float)ROBOT_START_ASSIST_FADE_MS;
  float floor=fminf(max_duty,ceiling*fminf(1.0f,fminf(rise,fade)));
  /* A floor on the applied output only: do not change the stored PID result or gains. */
  return (float)dir*fmaxf(floor,pid_duty*(float)dir);
}
#endif
void RobotCore_Init(RobotCore *r, const RobotConfig *cfg, uint32_t now)
{
  memset(r,0,sizeof(*r));
  r->config=*cfg;
  r->configured=(uint8_t)valid_config(cfg);
  r->faults=r->configured ? 0U : ROBOT_FAULT_CONFIG;
  r->battery_mv=0xffffU;
  r->previous_left=r->previous_right=32768U;
  r->last_tick_ms=r->last_velocity_ms=r->last_foreground_ms=now;
  r->timed_out=1;
  r->velocity_lease_ms=ROBOT_COMMAND_TIMEOUT_MS;
  RobotPID *p=&r->pid_left;
  p->kp=cfg->kp; p->ki=cfg->ki; p->kd=cfg->kd;
  p->integral_limit=cfg->integral_limit; p->output_limit=cfg->max_duty;
  r->pid_right=*p;
}
static void turn_assist_reset(RobotCore *r)
{
  r->turn_left=(RobotTurnAssist){0};
  r->turn_right=(RobotTurnAssist){0};
}
// 撤销闭环使能，同时清目标、斜坡、助推和积分，避免下次使能继承旧输出。
void RobotCore_Stop(RobotCore *r)
{
  r->enabled=0;
  r->target_left=r->target_right=0;
  r->ramp_left=r->ramp_right=0;
  r->duty_left=r->duty_right=0;
  r->stall_left_ms=r->stall_right_ms=r->polarity_ms=0;
  r->assist_left.direction=r->assist_right.direction=0;
  turn_assist_reset(r);
  pid_reset(r);
}
void RobotCore_LatchFault(RobotCore *r, uint16_t fault)
{ r->faults|=fault; r->assist_quiet_ms=0; RobotCore_Stop(r); }
void RobotCore_ForegroundAlive(RobotCore *r, uint32_t now) { r->last_foreground_ms=now; }
// 使能只表示底板允许跟随新命令，不直接给电机占空比；重复使能保留已有目标。
int RobotCore_Enable(RobotCore *r, int enable)
{
  if (!enable) { RobotCore_Stop(r); return 1; }
  if (!r->configured || r->faults || (r->config.battery_required && !r->battery_valid)) return 0;
  /* Repeated enable must not erase a running setpoint. */
  if (!r->enabled) {
    RobotCore_Stop(r); r->enabled=1; r->timed_out=0;
    /* One initial watchdog window to deliver the first velocity command. */
    r->last_velocity_ms=r->last_tick_ms;
    r->velocity_lease_ms=ROBOT_COMMAND_TIMEOUT_MS;
  }
  return 1;
}
int RobotCore_SetVelocity(RobotCore *r, float v, float w, uint32_t now)
{ return RobotCore_SetVelocityLease(r,v,w,now,ROBOT_COMMAND_TIMEOUT_MS); }
void RobotCore_SetGyro(RobotCore *r,float z,uint32_t sample_ms,int valid)
{ r->gyro_z_radps=z;r->gyro_ms=sample_ms;r->gyro_valid=(uint8_t)(valid && isfinite(z)); }
// 车体速度在这里换算为左右轮目标；超出最大轮速时等比例缩放两轮，尽量保留转弯比例。
int RobotCore_SetVelocityLease(RobotCore *r,float v,float w,uint32_t now,uint32_t lease_ms)
{
  if (lease_ms==0 || lease_ms>ROBOT_COMMAND_TIMEOUT_MS || !isfinite(v) || !isfinite(w) || fabsf(v)>r->config.max_linear_mps ||
      fabsf(w)>r->config.max_angular_radps) return 0;
  if (v==0.0f && w==0.0f)
  {
    r->target_left=r->target_right=r->ramp_left=r->ramp_right=0;
    r->duty_left=r->duty_right=0;
    r->assist_left.direction=r->assist_right.direction=0;
    turn_assist_reset(r);
    pid_reset(r);
    r->last_velocity_ms=now; r->velocity_lease_ms=lease_ms;r->timed_out=0;
    return 1;
  }
  if (!r->enabled || r->faults || !r->configured) return 0;
  float left=v-w*r->config.track_width_m*0.5f;
  float right=v+w*r->config.track_width_m*0.5f;
  float largest=fmaxf(fabsf(left),fabsf(right));
  if (largest>r->config.max_wheel_mps)
  { float scale=r->config.max_wheel_mps/largest; left*=scale; right*=scale; }
#if ROBOT_START_ASSIST_ENABLED
  /* Consider only the first nonzero command after both wheels were idle.
   * Fresh repeats, reversals and steering changes cannot schedule a new assist. */
  int low_speed=fmaxf(fabsf(left),fabsf(right))<=ROBOT_START_ASSIST_MAX_MPS;
  if (low_speed && r->target_left==0 && r->target_right==0 && r->assist_quiet_ms>=ROBOT_START_ASSIST_QUIET_MS) {
    const int turn60=v==0.0f && fabsf(w-ROBOT_START_ASSIST_TURN60_RAD_S)<0.0001f &&
                     right>=0.059f && right<=0.061f;
    /* The 60 mm/s turn uses the existing bounded handoff when movement
     * first begins below target. The ceiling and hard cutoff stay unchanged. */
    const int turn_transfer=turn60 || (v==0.0f && w>0.0f && right_forward_boost_band(right));
    assist_arm(&r->assist_left,left,0,turn_transfer);
    assist_arm(&r->assist_right,right,1,turn_transfer);
    r->assist_left.turn60_boost=r->assist_right.turn60_boost=(uint8_t)turn60;
  } else if (r->target_left!=left || r->target_right!=right) {
    /* Any changed setpoint cancels both transfers; repeats cannot renew either. */
    assist_cancel_transfer_on_change(&r->assist_left);
    assist_cancel_transfer_on_change(&r->assist_right);
    r->assist_left.turn60_boost=r->assist_right.turn60_boost=0;
  }
  r->assist_quiet_ms=0;
  if (!low_speed || r->assist_left.direction!=assist_direction(left)) r->assist_left.direction=0;
  if (!low_speed || r->assist_right.direction!=assist_direction(right)) r->assist_right.direction=0;
  /* A setpoint change can reduce, but never renew, the latched higher floor. */
  if (!right_forward_boost_band(right)) r->assist_right.right_forward_boost=0;
#endif
  r->target_left=left; r->target_right=right;
  r->last_velocity_ms=now; r->velocity_lease_ms=lease_ms;r->timed_out=0;
  return 1;
}
// 故障清除和电机重新使能分开，清故障不自动恢复上一次速度。
int RobotCore_ClearFaults(RobotCore *r)
{
  if (r->enabled || fabsf(r->speed_left)>0.02f || fabsf(r->speed_right)>0.02f || !r->configured) return 0;
  if (r->config.battery_required && (!r->battery_valid ||
      r->battery_mv<(uint32_t)r->config.battery_stop_mv+r->config.battery_hysteresis_mv)) return 0;
  r->faults=0;
  RobotCore_Stop(r);
  return 1;
}
// 里程清零仅在未使能且车轮近乎静止时允许；物理编码器计数器不随之清零。
int RobotCore_ResetOdometry(RobotCore *r)
{
  if (r->enabled || fabsf(r->speed_left)>0.02f || fabsf(r->speed_right)>0.02f) return 0;
  r->x_m=r->y_m=r->yaw_rad=0;
  r->total_left=r->total_right=0;
  return 1;
}
// 更新增益时必须处于未使能状态，修改后清除积分和上次测量值。
int RobotCore_SetPID(RobotCore *r, unsigned wheel, float kp, float ki, float kd)
{
  if (r->enabled || wheel>2U || !positive(kp) || kp>100.0f ||
      !isfinite(ki) || ki<0.0f || ki>100.0f || !isfinite(kd) || kd<0.0f || kd>10.0f) return 0;
  if (wheel==0 || wheel==2) { r->pid_left.kp=kp; r->pid_left.ki=ki; r->pid_left.kd=kd; }
  if (wheel==1 || wheel==2) { r->pid_right.kp=kp; r->pid_right.ki=ki; r->pid_right.kd=kd; }
  pid_reset(r);
  return 1;
}
// 低电量告警和锁存欠压是两层判断；回升迟滞防止告警反复翻转，持续低压后才触发欠压停车。
void RobotCore_BatterySample(RobotCore *r, int valid, uint16_t mv, uint32_t now)
{
  r->battery_time_ms=now;
  if (!valid || mv==0xffffU || mv==0U)
  {
    r->battery_valid=0; r->battery_mv=0xffffU;
    r->undervolt_pending=0;
    if (r->config.battery_required) RobotCore_LatchFault(r,ROBOT_FAULT_BATTERY);
    return;
  }
  r->battery_mv=mv;
  r->battery_valid=1;
  if (!r->config.battery_warn_mv) return;
  if (mv<r->config.battery_warn_mv) r->battery_warning=1;
  else if (mv>=(uint32_t)r->config.battery_warn_mv+r->config.battery_hysteresis_mv) r->battery_warning=0;
  // 低于停车阈值连续 300 ms 才锁存欠压；中途回升会清除本次计时。
  if (mv<r->config.battery_stop_mv)
  {
    if (!r->undervolt_pending) { r->undervolt_pending=1; r->undervolt_since_ms=now; }
    if ((uint32_t)(now-r->undervolt_since_ms)>=300U) RobotCore_LatchFault(r,ROBOT_FAULT_UNDERVOLT);
  }
  else r->undervolt_pending=0;
}
static uint32_t accumulate_time(uint32_t value, uint32_t dt, int active)
{ return active ? (value>2000U ? 2000U : value+dt) : 0U; }
/* Up to one initial pulse per wheel, plus one recovery only after verified
 * motion and a new stall. Both share the same bounded duty floor. */
// 低速原地转向的补偿按轮独立计时。第二次助推须先确认本轮持续转动过，且之后再次停滞。
static float demo_turn_floor(RobotTurnAssist *a, float target, float ramp, float speed,
                             int32_t delta, float duty, float max_duty, uint32_t elapsed)
{
  const int8_t direction=target<0.0f ? -1 : 1;
  if (a->direction!=direction) {
    *a=(RobotTurnAssist){0};
    a->direction=direction;
  }
  const float progress=direction*speed;
  uint16_t pulse_limit=a->pulses==2 ? ROBOT_DEMO_TURN_RECOVERY_PULSE_MS : ROBOT_DEMO_TURN_PULSE_MS;
  if (a->pulses==1 && a->driven_ms<ROBOT_DEMO_TURN_RECOVERY_DRIVE_MS) {
    /* The filtered speed comes from this wheel's encoder; a twitch or
     * a stalled wheel opposite a moving one cannot qualify for recovery. */
    a->driven_ms=(direction*delta>=0 && progress>=ROBOT_DEMO_TURN_MOVING_MPS) ?
                 (uint16_t)(a->driven_ms+elapsed) : 0U;
  }
  if (direction*duty<=0.0f || direction*ramp<=0.0f ||
      direction*delta<0 || progress<0.0f || progress>=fabsf(target)) {
    /* Leave braking, reverse encoder travel and target-speed control to PI. */
    a->still_ms=0;
    if (a->pulses) a->pulse_ms=pulse_limit;
    a->floor=0.0f;
    return duty;
  }
  const float ramp_fraction=fminf(1.0f,fabsf(ramp/target));
  const float base=fminf(max_duty,ROBOT_DEMO_TURN_FLOOR_DUTY)*ramp_fraction*
                   fmaxf(0.0f,1.0f-progress/ROBOT_DEMO_TURN_FLOOR_FADE_MPS);
  const int can_recover=a->pulses==1 && a->pulse_ms>=pulse_limit && a->floor<=base &&
                        a->driven_ms>=ROBOT_DEMO_TURN_RECOVERY_DRIVE_MS;
  if (!a->pulses || can_recover) {
    const uint16_t still_limit=can_recover ? ROBOT_DEMO_TURN_RECOVERY_STILL_MS : ROBOT_DEMO_TURN_STILL_MS;
    a->still_ms=(delta==0 && progress<ROBOT_DEMO_TURN_STILL_MPS && ramp_fraction>=0.95f) ?
                (uint16_t)(a->still_ms+elapsed) : 0U;
    if (a->still_ms>=still_limit) {
      ++a->pulses;
      pulse_limit=can_recover ? ROBOT_DEMO_TURN_RECOVERY_PULSE_MS : ROBOT_DEMO_TURN_PULSE_MS;
      a->still_ms=a->moving_ms=a->pulse_ms=0;
      a->floor=base;
    }
  } else {
    a->still_ms=0;
  }
  float goal=0.0f;
  if (a->pulses && a->pulse_ms<pulse_limit) {
    a->pulse_ms=(uint16_t)(a->pulse_ms+elapsed);
    a->moving_ms=(progress>=ROBOT_DEMO_TURN_MOVING_MPS) ? (uint16_t)(a->moving_ms+elapsed) : 0U;
    if (a->moving_ms>=ROBOT_DEMO_TURN_MOVING_MS) a->pulse_ms=pulse_limit;
    if (a->pulse_ms<pulse_limit) goal=fminf(max_duty,ROBOT_DEMO_TURN_PULSE_DUTY);
  }
  const float rate=goal>a->floor ? ROBOT_DEMO_TURN_DUTY_RISE_PER_S : ROBOT_DEMO_TURN_DUTY_FALL_PER_S;
  a->floor=slew(a->floor,goal,rate*0.001f*(float)elapsed);
  return direction*fmaxf(fabsf(duty),fmaxf(base,a->floor));
}

// 左右编码器计数差先换成轮位移；由轮位移更新车体位姿，由实际轮速和斜坡目标更新两轮 PI。
void RobotCore_Tick(RobotCore *r, uint32_t now, uint16_t left_raw, uint16_t right_raw)
{
  uint32_t elapsed=now-r->last_tick_ms;
  r->last_tick_ms=now;
  int32_t dl=RobotCore_EncoderDelta(left_raw,r->previous_left);
  int32_t dr=RobotCore_EncoderDelta(right_raw,r->previous_right);
  r->previous_left=left_raw; r->previous_right=right_raw;
  if (dl==-32768 || dr==-32768) RobotCore_LatchFault(r,ROBOT_FAULT_ENCODER);
  dl*=r->config.left_encoder_sign; dr*=r->config.right_encoder_sign;
  r->total_left+=dl; r->total_right+=dr;
  if (elapsed<5U || elapsed>30U || (uint32_t)(now-r->last_foreground_ms)>ROBOT_FOREGROUND_TIMEOUT_MS)
    RobotCore_LatchFault(r,ROBOT_FAULT_TIMING);
  // 命令续期超过有效期就停止输出。通信恢复后仍需走正常的使能和命令流程。
  if ((uint32_t)(now-r->last_velocity_ms)>=r->velocity_lease_ms)
  { r->timed_out=1; RobotCore_Stop(r); }
  if (r->config.battery_required && (!r->battery_valid ||
      (uint32_t)(now-r->battery_time_ms)>500U)) RobotCore_LatchFault(r,ROBOT_FAULT_BATTERY);
  if (!r->configured) { RobotCore_Stop(r); return; }
  float dt=(float)(elapsed ? elapsed : ROBOT_CONTROL_PERIOD_MS)*0.001f;
  // 轮胎转一圈行进约一个轮周长；除以每圈有效计数，得到单计数对应的米数。
  float meters_per_count=PI_F*r->config.wheel_diameter_m/(float)r->config.counts_per_rev;
  float left_distance=(float)dl*meters_per_count, right_distance=(float)dr*meters_per_count;
  /* More counts than the configured physical envelope indicate wrong CPR/noise.
   * 8 counts of margin avoids false positives on low-resolution encoders. */
  float maximum_count=r->config.max_wheel_mps*dt/meters_per_count*2.0f+8.0f;
  // 超出物理包络时保留诊断累计值，但不把异常增量积入位姿。
  if (fabsf((float)dl)>maximum_count || fabsf((float)dr)>maximum_count)
  {
    RobotCore_LatchFault(r,ROBOT_FAULT_ENCODER);
    /* Keep raw diagnostic counts, but reject a corrupt odometry increment. */
    left_distance=right_distance=0;
  }
  // 低速时单个编码器计数对瞬时速度影响明显；滤波值供轮速闭环使用，里程仍用本周期的位移增量。
  float alpha=r->config.filter_alpha;
  float raw_left=left_distance/dt, raw_right=right_distance/dt;
  r->speed_left+=alpha*(raw_left-r->speed_left);
  r->speed_right+=alpha*(raw_right-r->speed_right);
  // 双轮位移平均值得到车体中心前进量，位移差除以轮距得到航向变化。
  float ds=(left_distance+right_distance)*0.5f;
  float da=(right_distance-left_distance)/r->config.track_width_m;
  // 有效且未过期的陀螺样本按 gyro_weight 参与航向增量计算；权重为零时只用轮式里程计。
  r->fusion_active=(uint8_t)(r->gyro_valid && (uint32_t)(now-r->gyro_ms)<=ROBOT_IMU_STALE_MS &&
    isfinite(r->gyro_weight) && r->gyro_weight>0 && r->gyro_weight<=1);
  if(r->fusion_active) da=(1-r->gyro_weight)*da+r->gyro_weight*r->gyro_z_radps*dt;
  r->linear_mps=ds/dt;r->angular_radps=da/dt;
  // 用中间航向和圆弧修正积分平面位置；当转角趋近零时，用展开式避免除以零。
  float half=da*0.5f;
  float sinc=fabsf(half)<0.0001f ? 1.0f-half*half/6.0f : sinf(half)/half;
  float heading=r->yaw_rad+half;
  r->x_m+=ds*sinc*cosf(heading); r->y_m+=ds*sinc*sinf(heading);
  r->yaw_rad=remainderf(r->yaw_rad+da,2.0f*PI_F);
#if ROBOT_START_ASSIST_ENABLED
  assist_observe_idle(r,elapsed,dl,dr);
#endif
  if (!r->enabled || r->faults || r->timed_out) { RobotCore_Stop(r); return; }
  // 非零目标按每周期加速度上限逼近；目标为零时直接清斜坡，不保留旧的速度目标。
  r->ramp_left=r->target_left==0.0f ? 0.0f : slew(r->ramp_left,r->target_left,r->config.acceleration_mps2*dt);
  r->ramp_right=r->target_right==0.0f ? 0.0f : slew(r->ramp_right,r->target_right,r->config.acceleration_mps2*dt);
#if ROBOT_START_ASSIST_ENABLED
  const float prior_left=r->duty_left, prior_right=r->duty_right;
#endif
  // 左右轮分别算误差和输出，即使目标相同，两边也可以使用不同占空比。
  r->duty_left=RobotPID_Step(&r->pid_left,r->ramp_left,r->speed_left,dt);
  r->duty_right=RobotPID_Step(&r->pid_right,r->ramp_right,r->speed_right,dt);
#if ROBOT_START_ASSIST_ENABLED
  r->duty_left=assist_output(&r->assist_left,r->target_left,r->duty_left,prior_left,
                            r->speed_left,raw_left,dl,elapsed,r->config.max_duty);
  r->duty_right=assist_output(&r->assist_right,r->target_right,r->duty_right,prior_right,
                             r->speed_right,raw_right,dr,elapsed,r->config.max_duty);
#endif
  const float turn_speed=fabsf(r->target_left);
  if (r->target_left==-r->target_right && turn_speed>=ROBOT_DEMO_TURN_FLOOR_MIN_MPS &&
      turn_speed<=ROBOT_DEMO_TURN_FLOOR_MAX_MPS) {
    r->duty_left=demo_turn_floor(&r->turn_left,r->target_left,r->ramp_left,r->speed_left,dl,
                                 r->duty_left,r->config.max_duty,elapsed);
    r->duty_right=demo_turn_floor(&r->turn_right,r->target_right,r->ramp_right,r->speed_right,dr,
                                  r->duty_right,r->config.max_duty,elapsed);
  } else {
    turn_assist_reset(r);
  }
  // 堵转是以目标、占空比、编码器低速持续时间间接判断，未测电流。停转也可能达不到堵转的触发条件。
  r->stall_left_ms=accumulate_time(r->stall_left_ms,elapsed,
    fabsf(r->ramp_left)>0.05f && fabsf(r->duty_left)>0.35f && fabsf(r->speed_left)<0.01f);
  r->stall_right_ms=accumulate_time(r->stall_right_ms,elapsed,
    fabsf(r->ramp_right)>0.05f && fabsf(r->duty_right)>0.35f && fabsf(r->speed_right)<0.01f);
  r->polarity_ms=accumulate_time(r->polarity_ms,elapsed,
    (r->ramp_left*r->speed_left<0 && fabsf(r->speed_left)>0.05f) ||
    (r->ramp_right*r->speed_right<0 && fabsf(r->speed_right)>0.05f));
  uint16_t faults=0;
  if (r->stall_left_ms>=800U) faults|=ROBOT_FAULT_STALL_LEFT;
  if (r->stall_right_ms>=800U) faults|=ROBOT_FAULT_STALL_RIGHT;
  if (r->polarity_ms>=200U) faults|=ROBOT_FAULT_ENCODER;
  if (faults) RobotCore_LatchFault(r,faults);
}

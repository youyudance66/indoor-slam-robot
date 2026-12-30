#include "robot_core.h"
#include "robot_config.h"
#include "robot_protocol.h"
#include "byte_ring.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static unsigned received;
static uint8_t last_cmd,last_length,last_data[ROBOT_MAX_PAYLOAD];
static void on_frame(void *ctx,uint8_t cmd,const uint8_t *data,uint8_t len)
{ assert(ctx==&received); ++received; last_cmd=cmd; last_length=len; memcpy(last_data,data,len); }
static void feed(RobotParser *p,const uint8_t *b,size_t n,uint32_t now)
{ for(size_t i=0;i<n;++i) RobotParser_Feed(p,b[i],now); }
static RobotConfig config(void)
{
  RobotConfig c={0};
  c.hardware_confirmed=1; c.wheel_diameter_m=0.065f; c.track_width_m=0.15f;
  c.counts_per_rev=1400; c.left_encoder_sign=c.right_encoder_sign=1;
  c.max_linear_mps=0.8f; c.max_angular_radps=6.0f; c.max_wheel_mps=1.2f;
  c.acceleration_mps2=0.8f; c.max_duty=0.95f; c.filter_alpha=1.0f;
  c.kp=1.0f; c.ki=2.0f; c.kd=0; c.integral_limit=0.5f;
  return c;
}
static void tick(RobotCore *r,uint32_t t,uint16_t l,uint16_t rr)
{ RobotCore_ForegroundAlive(r,t); RobotCore_Tick(r,t,l,rr); }
static void test_protocol(void)
{
  RobotParser p; RobotParser_Init(&p,on_frame,&received);
  uint8_t frame[ROBOT_MAX_FRAME],data[]={0xaa,0x55,0,0xff};
  size_t n=RobotFrame_Encode(CMD_VELOCITY,data,4,frame,sizeof(frame));
  assert(n==9);
  const uint8_t noise[]={0,0x55,0xaa}; feed(&p,noise,sizeof(noise),0);
  feed(&p,frame,n,1); assert(received==1 && last_cmd==CMD_VELOCITY && last_length==4 && !memcmp(data,last_data,4));
  feed(&p,frame,n,2); feed(&p,frame,n,2); assert(received==3);
  frame[n-1]^=1; feed(&p,frame,n,3); assert(received==3 && p.bad_checksum);
  frame[n-1]^=1; feed(&p,frame,n,4); assert(received==4);
  uint8_t too_long[]={0xaa,0x55,1,255}; feed(&p,too_long,4,5); feed(&p,frame,n,5);
  assert(received==5 && p.bad_length);
  feed(&p,frame,4,10); feed(&p,frame,n,70); assert(received==6 && p.timed_out);
  /* A broken outer frame must not hide a valid nested frame indefinitely. */
  uint8_t nested[]={0xaa,0x55,0xff,5,0xaa,0x55,CMD_ESTOP,0,3,0};
  feed(&p,nested,sizeof(nested),71); assert(received==7 && last_cmd==CMD_ESTOP);
  memset(data,0xff,sizeof(data)); Robot_PutU16(data,0xfffe); assert(Robot_GetI16(data)==-2);
  Robot_PutU32(frame,0x80000000U); assert(Robot_GetI32(frame)==(-2147483647-1));
  assert(RobotFrame_Encode(0,NULL,1,frame,sizeof(frame))==0);
  assert(RobotFrame_Encode(0,data,4,frame,2)==0);
  /* Deterministic fuzz plus a known frame after a parser gap. */
  srand(1234);
  for(unsigned i=0;i<200000;++i) RobotParser_Feed(&p,(uint8_t)rand(),100+i/100);
  unsigned before=received; n=RobotFrame_Encode(CMD_ESTOP,NULL,0,frame,sizeof(frame));
  feed(&p,frame,n,10000); assert(received==before+1 && last_cmd==CMD_ESTOP);
  uint8_t maxdata[ROBOT_MAX_PAYLOAD]; memset(maxdata,0xaa,sizeof(maxdata));
  n=RobotFrame_Encode(0x66,maxdata,sizeof(maxdata),frame,sizeof(frame));
  feed(&p,frame,n,10001); assert(last_length==ROBOT_MAX_PAYLOAD);
  RobotParser_Init(&p,on_frame,&received);
  feed(&p,frame,4,0xfffffff0U); RobotParser_Expire(&p,0x40U); assert(p.used==0 && p.timed_out==1);
}
static void test_ring(void)
{
  ByteRing r={0}; uint8_t b;
  assert(!ByteRing_Pop(&r,&b));
  for(unsigned i=0;i<256;++i) assert(ByteRing_Push(&r,(uint8_t)i));
  assert(!ByteRing_Push(&r,0));
  for(unsigned i=0;i<256;++i) { assert(ByteRing_Pop(&r,&b)); assert(b==(uint8_t)i); }
  for(unsigned i=0;i<200000;++i) { assert(ByteRing_Push(&r,(uint8_t)i)); assert(ByteRing_Pop(&r,&b)); assert(b==(uint8_t)i); }
  assert(ByteRing_Push(&r,1)); ByteRing_Clear(&r); assert(!ByteRing_Pop(&r,&b));
}
static void test_pid(void)
{
  RobotPID p={.kp=2,.ki=5,.kd=0,.integral_limit=0.5f,.output_limit=0.8f};
  for(unsigned i=0;i<10000;++i) assert(fabsf(RobotPID_Step(&p,10,0,0.01f))<=0.800001f);
  assert(p.integral==0); assert(RobotPID_Step(&p,0,0,0.01f)==0);
  assert(RobotPID_Step(&p,NAN,0,0.01f)==0);
  assert(RobotPID_Step(&p,1,0,0)==0);
}
static void test_core(void)
{
  RobotConfig c=config(); RobotCore r;
  c.hardware_confirmed=0; RobotCore_Init(&r,&c,0); assert(r.faults & ROBOT_FAULT_CONFIG);
  assert(!RobotCore_Enable(&r,1)); assert(!RobotCore_SetVelocity(&r,0.1f,0,0));
  c=config(); RobotCore_Init(&r,&c,0); assert(r.configured && RobotCore_Enable(&r,1));
  tick(&r,10,32768,32768); assert(r.enabled); /* enable ACK may precede speed */
  assert(RobotCore_SetVelocity(&r,0.1f,1.0f,10));
  assert(fabsf(r.target_left-0.025f)<0.00001f && fabsf(r.target_right-0.175f)<0.00001f);
  assert(!RobotCore_SetVelocity(&r,NAN,0,10));
  assert(!RobotCore_SetVelocity(&r,0.801f,0,10));
  assert(RobotCore_SetVelocity(&r,0.8f,6,10));
  assert(fabsf(r.target_right-1.2f)<0.00001f); /* curvature-preserving saturation */
  assert(RobotCore_SetVelocity(&r,0.1f,0,10));
  for(uint32_t t=20;t<510;t+=10) tick(&r,t,32768,32768);
  assert(r.enabled); tick(&r,510,32768,32768);
  assert(!r.enabled && r.timed_out && r.duty_left==0 && r.duty_right==0);
  assert(!RobotCore_SetVelocity(&r,0.1f,0,520));
  assert(RobotCore_Enable(&r,1)); assert(RobotCore_SetVelocity(&r,0.1f,0,520));
  RobotCore_LatchFault(&r,ROBOT_FAULT_ESTOP); assert(!r.enabled && !RobotCore_Enable(&r,1));
  assert(RobotCore_SetVelocity(&r,0,0,520)); assert(r.faults & ROBOT_FAULT_ESTOP);
  assert(RobotCore_ClearFaults(&r)); assert(!r.enabled);
  assert(RobotCore_EncoderDelta(3,65534)==5 && RobotCore_EncoderDelta(65534,3)==-5);
  RobotCore_Init(&r,&c,0); r.previous_left=r.previous_right=65534;
  tick(&r,10,3,3); assert(r.total_left==5 && r.total_right==5);
  assert(fabsf(r.x_m-5*3.14159265f*0.065f/1400)<1e-6f && fabsf(r.y_m)<1e-6f);
  RobotCore_Init(&r,&c,0); tick(&r,10,32767,32769);
  assert(fabsf(r.x_m)<1e-6f && r.yaw_rad>0); /* positive yaw is CCW */
  RobotCore_Init(&r,&c,0xfffffff0U); assert(RobotCore_Enable(&r,1));
  assert(RobotCore_SetVelocity(&r,0.1f,0,0xfffffff0U));
  for(uint32_t d=10;d<=500;d+=10) tick(&r,0xfffffff0U+d,32768,32768);
  assert(r.timed_out && !r.enabled); /* uint32 tick rollover */
  RobotCore_Init(&r,&c,0); RobotCore_Tick(&r,110,32768,32768);
  assert(r.faults & ROBOT_FAULT_TIMING);
  RobotCore_Init(&r,&c,0); assert(RobotCore_Enable(&r,1));
  for(uint32_t t=10;t<2500;t+=10) {
    if(t%100==10 && !r.faults) assert(RobotCore_SetVelocity(&r,0.6f,0,t));
    tick(&r,t,32768,32768);
  }
  assert((r.faults & ROBOT_FAULT_STALL_LEFT) && (r.faults & ROBOT_FAULT_STALL_RIGHT) && !r.enabled);
  c.battery_required=1; c.battery_warn_mv=7000; c.battery_stop_mv=6400; c.battery_hysteresis_mv=200;
  RobotCore_Init(&r,&c,0); assert(!RobotCore_Enable(&r,1));
  RobotCore_BatterySample(&r,1,7400,0); assert(RobotCore_Enable(&r,1));
  RobotCore_BatterySample(&r,1,6300,100); assert(!(r.faults & ROBOT_FAULT_UNDERVOLT));
  RobotCore_BatterySample(&r,1,6300,400); assert(r.faults & ROBOT_FAULT_UNDERVOLT);
  assert(!RobotCore_ClearFaults(&r)); RobotCore_BatterySample(&r,1,6700,410);
  assert(RobotCore_ClearFaults(&r)); assert(r.battery_warning);
  RobotCore_BatterySample(&r,1,7300,420); assert(!r.battery_warning);
  RobotCore_BatterySample(&r,0,0,430); assert(r.faults & ROBOT_FAULT_BATTERY);
}
static void test_closed_loop_simulation(void)
{
  RobotConfig c=config(); c.filter_alpha=0.35f;
  RobotCore r; RobotCore_Init(&r,&c,0); assert(RobotCore_Enable(&r,1));
  float actual_l=0,actual_r=0,count_l=32768,count_r=32768;
  for(uint32_t t=10;t<=10000;t+=10) {
    if(t%100==10) assert(RobotCore_SetVelocity(&r,0.3f,0,t));
    /* A first-order example motor, NOT the user's measured motor. */
    actual_l+=(r.duty_left*0.9f-actual_l)*0.08f;
    actual_r+=(r.duty_right*1.0f-actual_r)*0.08f;
    count_l+=actual_l*0.01f/(3.14159265f*c.wheel_diameter_m)*c.counts_per_rev;
    count_r+=actual_r*0.01f/(3.14159265f*c.wheel_diameter_m)*c.counts_per_rev;
    tick(&r,t,(uint16_t)(uint32_t)count_l,(uint16_t)(uint32_t)count_r);
    assert(!r.faults && fabsf(r.duty_left)<=c.max_duty && fabsf(r.duty_right)<=c.max_duty);
  }
  assert(fabsf(actual_l-0.3f)<0.015f && fabsf(actual_r-0.3f)<0.015f);
  printf("Example plant simulation final speed L=%.4f R=%.4f m/s\n",actual_l,actual_r);
}
static void test_gateway_lease_and_fusion(void)
{
  RobotConfig c=config();RobotCore r;RobotCore_Init(&r,&c,0);
  assert(RobotCore_Enable(&r,1));
  assert(RobotCore_SetVelocityLease(&r,0.1f,0,0,75));
  tick(&r,70,32768,32768); /* timing fault irrelevant to lease test */
  assert(!r.timed_out);tick(&r,80,32768,32768);assert(r.timed_out && !r.enabled);
  RobotCore_Init(&r,&c,0xffffffe0U);assert(RobotCore_Enable(&r,1));
  assert(!RobotCore_SetVelocityLease(&r,0.1f,0,0xffffffe0U,501));
  assert(RobotCore_SetVelocityLease(&r,0.1f,0,0xffffffe0U,50));
  tick(&r,0x11U,32768,32768);assert(!r.timed_out);
  tick(&r,0x12U,32768,32768);assert(r.timed_out);
  RobotCore_Init(&r,&c,0);r.gyro_weight=0.8f;
  RobotCore_SetGyro(&r,1.0f,0,1);
  for(unsigned t=10;t<=100;t+=10) tick(&r,t,32768,32768);
  assert(r.fusion_active && fabsf(r.yaw_rad-0.08f)<0.0001f);
  tick(&r,110,32768,32768);assert(!r.fusion_active && fabsf(r.angular_radps)<0.001f);
  float yaw=r.yaw_rad;RobotCore_SetGyro(&r,NAN,110,1);tick(&r,120,32768,32768);
  assert(!r.fusion_active && r.yaw_rad==yaw);
}

#if ROBOT_START_ASSIST_ENABLED
static float plain_pi(const RobotPID *pid, float target, float speed)
{
  float duty=pid->kp*(target-speed)+pid->integral;
  return fminf(pid->output_limit,fmaxf(-pid->output_limit,duty));
}
static void expect_plain_left(const RobotCore *r)
{ assert(fabsf(r->duty_left-plain_pi(&r->pid_left,r->ramp_left,r->speed_left))<1e-6f); }
static void assist_ready(RobotCore *r, RobotConfig c)
{
  c.wheel_diameter_m=ROBOT_WHEEL_DIAMETER_M; c.track_width_m=ROBOT_TRACK_WIDTH_M;
  c.filter_alpha=ROBOT_SPEED_FILTER_ALPHA;
  RobotCore_Init(r,&c,0);
  for (uint32_t t=10;t<=160;t+=10) tick(r,t,32768,32768);
  assert(RobotCore_Enable(r,1));
}
static void test_calibrated_right_forward_ceiling(void)
{
  RobotConfig c=config();RobotCore r;
  for (int i=0;i<4;++i) {
    const float velocity[]={0.046f,-0.046f,0.060f,0.050f};
    assist_ready(&r,c);
    assert(RobotCore_SetVelocity(&r,velocity[i],0,160));
    for(uint32_t t=170;t<=290;t+=10) tick(&r,t,32768,32768);
    assert(fabsf(fabsf(r.duty_left)-0.120f)<1e-6f);
    assert(fabsf(fabsf(r.duty_right)-(i==0 ? 0.140f : 0.120f))<1e-6f);
  }
  /* The higher floor must be latched at start, and cannot return after leaving band. */
  assist_ready(&r,c);
  assert(RobotCore_SetVelocity(&r,0.046f,0,160));
  for(uint32_t t=170;t<=290;t+=10) tick(&r,t,32768,32768);
  assert(RobotCore_SetVelocity(&r,0.060f,0,290));
  tick(&r,300,32768,32768); assert(fabsf(r.duty_right-0.120f)<1e-6f);
  assert(RobotCore_SetVelocity(&r,0.046f,0,300));
  tick(&r,310,32768,32768); assert(fabsf(r.duty_right-0.120f)<1e-6f);
  for(uint32_t t=320;t<=460;t+=10) tick(&r,t,32768,32768);
  assert(fabsf(r.duty_right-plain_pi(&r.pid_right,r.ramp_right,r.speed_right))<1e-6f);

  assist_ready(&r,c);
  assert(RobotCore_SetVelocity(&r,0.060f,0,160));
  for(uint32_t t=170;t<=290;t+=10) tick(&r,t,32768,32768);
  assert(RobotCore_SetVelocity(&r,0.046f,0,290));
  tick(&r,300,32768,32768); assert(fabsf(r.duty_right-0.120f)<1e-6f);

  /* Lease expiry still zeroes output with the higher floor active. */
  assist_ready(&r,c);
  assert(RobotCore_SetVelocityLease(&r,0.046f,0,160,140));
  for(uint32_t t=170;t<=290;t+=10) tick(&r,t,32768,32768);
  assert(fabsf(r.duty_right-0.140f)<1e-6f);
  tick(&r,300,32768,32768);
  assert(r.timed_out && !r.enabled && r.duty_left==0 && r.duty_right==0);
}
static void test_start_assist_wheel_exit_and_reverse(void)
{
  RobotConfig c=config();RobotCore r;
  assist_ready(&r,c);
  assert(RobotCore_SetVelocity(&r,0,0.8f,160)); /* Outside the scoped transfer band. */
  for(uint32_t t=170;t<=290;t+=10) {
    tick(&r,t,32768,32768);
    assert(r.duty_left<=0 && r.duty_right>=0);
    assert(fabsf(r.duty_left)<=0.120001f && fabsf(r.duty_right)<=0.140001f);
  }
  assert(r.duty_left< -0.115f && r.duty_right>0.115f);
  tick(&r,300,32767,32768);
  assert(r.duty_left< -0.115f);
  tick(&r,310,32765,32768); /* Three counts over two ticks are not enough. */
  assert(r.duty_left< -0.115f);
  tick(&r,320,32764,32768);
  assert(r.duty_left< -0.115f);
  tick(&r,330,32763,32768);
  assert(r.duty_left< -0.115f);
  tick(&r,340,32763,32768); /* No progress: the five-tick streak must restart. */
  assert(r.duty_left< -0.115f);
  uint16_t left_count=32763;
  for(uint32_t t=350;t<=380;t+=10) {
    tick(&r,t,--left_count,32768);
    assert(r.duty_left< -0.115f);
  }
  tick(&r,390,--left_count,32768); /* Fifth consecutive tick returns control to PI. */
  expect_plain_left(&r);
  assert(r.duty_right>0.115f);
  tick(&r,400,left_count,32767); /* Opposite rotation cancels the right boost. */
  assert(fabsf(r.duty_right-plain_pi(&r.pid_right,r.ramp_right,r.speed_right))<1e-6f);
}
static void turn_ready(RobotCore *r)
{
  assist_ready(r,config());
  r->pid_right.kp=ROBOT_PID_RIGHT_KP;
}
static void test_left60_start_assist_floor(void)
{
  RobotCore r;
  /* No encoder motion, as in the opening 300 ms of the on-ground trace. */
  turn_ready(&r);
  for (uint32_t ms=10; ms<=310; ms+=10) {
    uint32_t t=160+ms;
    if (ms%40==10) assert(RobotCore_SetVelocityLease(&r,0,1.171f,t-10,180));
    tick(&r,t,32768,32768);
    if (ms==120 || ms==200) {
      assert(fabsf(r.duty_left+0.140f)<1e-6f);
      assert(fabsf(r.duty_right-0.140f)<1e-6f);
    }
    if (ms>=300) {
      expect_plain_left(&r);
      assert(fabsf(r.duty_right-plain_pi(&r.pid_right,r.ramp_right,r.speed_right))<1e-6f);
    }
  }
  /* Same approximate wheel speed with a different chassis command cannot
   * receive the special floor. Includes wired single-wheel/straight trials. */
  const float velocities[]={0.060f, 0.030f, 0.0f};
  const float yaws[]={0, 0.585f, -1.171f};
  for (unsigned i=0;i<3;++i) {
    turn_ready(&r);
    assert(RobotCore_SetVelocity(&r,velocities[i],yaws[i],160));
    for(uint32_t t=170;t<=280;t+=10) tick(&r,t,32768,32768);
    assert(fabsf(r.duty_left)<=0.120001f && fabsf(r.duty_right)<=0.120001f);
  }
  /* A change can drop the greater floor, but returning to 1.171 while
   * still moving cannot rearm it. Passing through zero stops both outputs. */
  turn_ready(&r);
  assert(RobotCore_SetVelocity(&r,0,1.171f,160));
  for(uint32_t t=170;t<=280;t+=10) tick(&r,t,32768,32768);
  assert(RobotCore_SetVelocity(&r,0,1.15f,280));
  tick(&r,290,32768,32768);
  assert(fabsf(r.duty_left)<=0.120001f && fabsf(r.duty_right)<=0.120001f);
  assert(RobotCore_SetVelocity(&r,0,1.171f,290));
  tick(&r,300,32768,32768);
  assert(fabsf(r.duty_left)<=0.120001f && fabsf(r.duty_right)<=0.120001f);
  assert(RobotCore_SetVelocity(&r,0,0,300));
  tick(&r,310,32768,32768);
  assert(r.duty_left==0 && r.duty_right==0);
}
static void test_left_turn_handoff_trace(void)
{
  RobotCore r;
  uint16_t l=32768, rr=32768;
  float last_l=0, last_r=0;
  turn_ready(&r);
  for (uint32_t ms=10; ms<=320; ms+=10) {
    uint32_t t=160+ms;
    if (ms%40==10) assert(RobotCore_SetVelocityLease(&r,0,0.9f,t-10,180));
    if (ms>=130 && ms<=170) { --l; rr+=2; }
    tick(&r,t,l,rr);
    assert(r.duty_left<=0 && r.duty_right>=0);
    assert(-r.duty_left<=0.120001f && r.duty_right<=0.140001f);
    if (ms>=170 && ms<=300) {
      assert(last_l+r.duty_left<=0.020f && last_r-r.duty_right<=0.020f);
    }
    if (ms==220) assert(-r.duty_left>=0.094f && r.duty_right>=0.107f);
    if (ms>=300) {
      expect_plain_left(&r);
      assert(fabsf(r.duty_right-plain_pi(&r.pid_right,r.ramp_right,r.speed_right))<1e-6f);
    }
    last_l=-r.duty_left;
    last_r=r.duty_right;
  }
}
static void expect_plain_pair(const RobotCore *r)
{
  expect_plain_left(r);
  assert(fabsf(r->duty_right-plain_pi(&r->pid_right,r->ramp_right,r->speed_right))<1e-6f);
}
/* Replay short sub-target encoder bursts seen as the higher floor releases
 * on the floor. Hand the applied duty back gradually, only inside 300 ms. */
static void test_left60_handoff_after_first_counts(void)
{
  RobotCore r;
  uint16_t left=32768, right=32768;
  float prior_left=0, prior_right=0;
  turn_ready(&r);
  for(uint32_t ms=10;ms<=310;ms+=10) {
    if (ms%40==10) assert(RobotCore_SetVelocityLease(&r,0,1.171f,150+ms,180));
    if (ms>=130 && ms<=170) { --left; right+=2; }
    tick(&r,160+ms,left,right);
    if (ms>=170 && ms<300) {
      assert(prior_left+r.duty_left<=0.030f);
      assert(prior_right-r.duty_right<=0.030f);
      assert(r.duty_left>=-0.140001f && r.duty_right<=0.140001f);
    }
    if(ms==170) {
      assert(r.duty_left< -0.120f);
      assert(r.duty_right>0.120f);
    }
    if (ms>=300) expect_plain_pair(&r);
    prior_left=-r.duty_left;
    prior_right=r.duty_right;
  }
}
static void test_left_turn_transfer_cancellation(void)
{
  for (int event=0;event<10;++event) {
    RobotCore r;
    uint16_t l=32768, rr=32768;
    turn_ready(&r);
    assert(RobotCore_SetVelocityLease(&r,0,0.9f,160,180));
    for (uint32_t ms=10;ms<=170;ms+=10) {
      if (ms>=130) { --l; rr+=2; }
      tick(&r,160+ms,l,rr);
    }
    assert(r.duty_left< -0.115f && r.duty_right>0.135f);
    if (event==0) assert(RobotCore_SetVelocity(&r,0,0,330));
    if (event==1) assert(RobotCore_Enable(&r,0));
    if (event==2) RobotCore_LatchFault(&r,ROBOT_FAULT_ESTOP);
    if (event==3) tick(&r,340,l,rr); /* 180 ms lease expires. */
    if (event==4) tick(&r,361,l,rr); /* Timing fault before any new output. */
    if (event<=4) {
      assert(r.duty_left==0 && r.duty_right==0 && r.target_left==0 && r.target_right==0);
      assert(r.pid_left.integral==0 && r.pid_right.integral==0);
      if (event==3) assert(r.timed_out && !r.enabled);
      if (event==4) assert((r.faults&ROBOT_FAULT_TIMING) && !r.enabled);
      continue;
    }
    assert(RobotCore_SetVelocityLease(&r,0,0.9f,330,180));
    if (event==5) assert(RobotCore_SetVelocity(&r,0,-0.9f,330));
    if (event==6) assert(RobotCore_SetVelocity(&r,0,0.91f,330)); /* Same band, changed setpoint. */
    if (event==7) assert(RobotCore_SetVelocity(&r,0.090f,0,330));
    if (event==8) { l-=6; rr+=6; } /* Raw speed reaches target before filtered speed. */
    if (event==9) { ++l; --rr; } /* Opposite encoder counts. */
    tick(&r,340,l,rr);
    assert(r.enabled && !r.faults);
    expect_plain_pair(&r);
    for (uint32_t t=350;t<=440;t+=10) {
      assert(RobotCore_SetVelocityLease(&r,0,0.9f,t-10,180));
      tick(&r,t,l,rr);
      expect_plain_pair(&r); /* Can't restart while the chassis command remains active. */
    }
  }
}
/* Reproduce the stalled 33 mm/s wheel targets seen in live click navigation. */
static void demo_turn_at_rest(RobotCore *r, float v, float w, float duty_limit)
{
  RobotConfig c=config();
  c.max_duty=duty_limit;
  assist_ready(r,c);
  r->pid_right.kp=ROBOT_PID_RIGHT_KP;
  for (uint32_t t=170;t<=520;t+=10) {
    if (t%40==10) assert(RobotCore_SetVelocityLease(r,v,w,t-10,180));
    tick(r,t,32768,32768);
  }
}
static void test_demo_low_speed_turn_floor(void)
{
  RobotCore r;
  for (int s=-1;s<=1;s+=2) {
    int left_dir=-s, right_dir=s;
    demo_turn_at_rest(&r,0,s*0.65f,0.95f);
    /* Startup assist expired; the bounded pulse is still pushing both stalled wheels. */
    assert(fabsf(left_dir*r.duty_left-0.175f)<1e-6f);
    assert(fabsf(right_dir*r.duty_right-0.175f)<1e-6f);

    /* A reversed encoder tick must not get additional duty on that wheel. */
    uint16_t l=(uint16_t)(32768-left_dir), rr=32768;
    tick(&r,530,l,rr);
    expect_plain_left(&r);
    assert(fabsf(right_dir*r.duty_right-0.175f)<1e-6f);

    for (uint32_t t=540;t<=600;t+=10) {
      if (t%40==20) assert(RobotCore_SetVelocityLease(&r,0,s*0.65f,t-10,180));
      l=(uint16_t)(l+4*left_dir); rr=(uint16_t)(rr+4*right_dir);
      tick(&r,t,l,rr);
    }
    expect_plain_pair(&r); /* Encoders report movement: back to PI. */
    assert(RobotCore_SetVelocityLease(&r,0,0,600,180));
    tick(&r,610,l,rr);
    assert(r.duty_left==0 && r.duty_right==0);

    for (int stop=0;stop<3;++stop) {
      demo_turn_at_rest(&r,0,s*0.65f,0.95f);
      if (stop==0) {
        for (uint32_t t=530;t<=690;t+=10) tick(&r,t,32768,32768);
        assert(r.timed_out);
      } else if (stop==1) {
        RobotCore_Enable(&r,0);
        tick(&r,530,32768,32768);
      } else {
        RobotCore_LatchFault(&r,ROBOT_FAULT_ENCODER);
        tick(&r,530,32768,32768);
      }
      assert(!r.enabled && r.duty_left==0 && r.duty_right==0);
    }

    demo_turn_at_rest(&r,0,s*0.65f,0.08f);
    assert(fabsf(r.duty_left)<=0.080001f && fabsf(r.duty_right)<=0.080001f);
    demo_turn_at_rest(&r,0.001f,s*0.65f,0.95f); /* Arc, not an in-place turn. */
    expect_plain_pair(&r);
    demo_turn_at_rest(&r,0,s*0.45f,0.95f); /* Wheel target below the band. */
    expect_plain_pair(&r);
    demo_turn_at_rest(&r,0,s*0.92f,0.95f); /* Wheel target above the band. */
    expect_plain_pair(&r);
  }
}
/* Replay the observed 37 mm/s request against a finite breakaway load.
 * At rest, mock wheel counts stay fixed below 160 permille; do not conflate a
 * synthetic threshold with the physical tire or support wheel. */
static void test_turn_breakaway_pulse(void)
{
  for (int sign=-1;sign<=1;sign+=2) {
    RobotCore r;
    RobotConfig c=config();
    assist_ready(&r,c);
    uint16_t l=32768, rr=32768;
    uint32_t started=0;
    float peak=0.0f;
    for (uint32_t t=170;t<=1320;t+=10) {
      if (t%40==10) assert(RobotCore_SetVelocityLease(&r,0,sign*0.72f,t-10,180));
      if (!started && -sign*r.duty_left>=0.160f && sign*r.duty_right>=0.160f) started=t;
      if (started && t<=started+110) { l-=2*sign; rr+=2*sign; }
      tick(&r,t,l,rr);
      peak=fmaxf(peak,fmaxf(fabsf(r.duty_left),fabsf(r.duty_right)));
      if (t<=300) assert(peak<=0.140001f);
      if (started && t==started+100) {
        assert(fabsf(r.duty_left)<0.155f && fabsf(r.duty_right)<0.155f);
        assert(fabsf(r.duty_left)>0.080f && fabsf(r.duty_right)>0.080f);
      }
    }
    assert(started && started<=430);
    assert(peak<=0.175001f);
    /* Finite assistance has faded after the renewed stall. */
    assert(fabsf(r.duty_left-(-sign*0.140f))<1e-6f);
    assert(fabsf(r.duty_right-(sign*0.140f))<1e-6f);
    assert(RobotCore_SetVelocityLease(&r,0,0,1320,180));
    assert(r.duty_left==0 && r.duty_right==0);
  }
}
/* One wheel breaks away and then stops again; its partner never breaks away.
 * Verify visible duty, rather than internal flags, and exercise every stop
 * while the second pulse is active. */
static void test_turn_recovery(void)
{
  for (int sign=-1;sign<=1;sign+=2) {
    for (int left=0;left<=1;++left) {
      for (int stop=0;stop<=4;++stop) {
        RobotConfig c=config(); RobotCore r;
        c.ki=0.0f; /* Distinguish the duty floor from normal integral action. */
        assist_ready(&r,c);
        uint16_t l=32768, rr=32768;
        uint32_t recovered=0;
        float recovery_peak=0;
        for (uint32_t t=170;t<=1900;t+=10) {
          if (t%40==10) assert(RobotCore_SetVelocityLease(&r,0,sign*0.72f,t-10,180));
          if ((t>=430 && t<=740) || (t>=1150 && t<=1350)) {
            if (left) l=(uint16_t)(l-3*sign);
            else rr=(uint16_t)(rr+3*sign);
          }
          tick(&r,t,l,rr);
          const float duty=fabsf(left ? r.duty_left : r.duty_right);
          const float other=fabsf(left ? r.duty_right : r.duty_left);
          assert(duty<=0.175001f && other<=0.175001f);
          if (t>=670) assert(other<=0.140001f); /* No motion: no second pulse. */
          if (t>=750 && t<=940) assert(duty<=0.140001f); /* Wait through transient pauses. */
          if (t>940 && t<1150) recovery_peak=fmaxf(duty,recovery_peak);
          if (t>940 && !recovered && duty>=0.165f) {
            assert(t<=1120);
            recovered=t;
            if (stop==1) assert(RobotCore_SetVelocityLease(&r,0,0,t,180));
            if (stop==2) assert(RobotCore_Enable(&r,0));
            if (stop==3) RobotCore_LatchFault(&r,ROBOT_FAULT_ESTOP);
            if (stop==4) {
              /* Confirm timeout cuts the still-active pulse on the next tick. */
              assert(RobotCore_SetVelocityLease(&r,0,sign*0.72f,t-10,20));
              tick(&r,t+10,l,rr);
              assert(r.timed_out && !r.enabled);
            }
            if (stop) {
              assert(r.duty_left==0 && r.duty_right==0 && r.target_left==0 && r.target_right==0);
              break;
            }
          }
          if (t>=1280) assert(duty<=0.140001f); /* A later stall cannot trigger a third pulse. */
        }
        assert(recovered);
        if (!stop) assert(recovery_peak>=0.17499f);
      }
    }
  }
}
static void test_straight_90_always_plain_pi(void)
{
  const float commands[]={-0.09f,0.09f};
  for (unsigned i=0;i<sizeof(commands)/sizeof(commands[0]);++i) {
    RobotCore r;
    uint16_t l=32768, rr=32768;
    int dir=commands[i]>0 ? 1 : -1;
    turn_ready(&r);
    for (uint32_t ms=10;ms<=450;ms+=10) {
      if (ms%40==10) assert(RobotCore_SetVelocityLease(&r,commands[i],0,150+ms,180));
      if (ms>=130) { l=(uint16_t)(l+2*dir); rr=(uint16_t)(rr+3*dir); }
      tick(&r,160+ms,l,rr);
      expect_plain_pair(&r);
    }
  }
}
static void test_start_assist_timeout_and_rearming(void)
{
  RobotConfig c=config();RobotCore r;
  assist_ready(&r,c);
  assert(RobotCore_SetVelocity(&r,0.046f,0,160));
  for(uint32_t t=170;t<=510;t+=10) {
    if(t%50==20) assert(RobotCore_SetVelocity(&r,0.046f,0,t));
    tick(&r,t,32768,32768);
    if(t==290) assert(r.duty_left>0.115f);
    if(t>=460) expect_plain_left(&r);
  }
  /* A short neutral blip must not schedule another boost. */
  assert(RobotCore_SetVelocity(&r,0,0,510));
  for(uint32_t t=520;t<=560;t+=10) tick(&r,t,32768,32768);
  assert(RobotCore_SetVelocity(&r,0.046f,0,560));
  for(uint32_t t=570;t<=690;t+=10) {tick(&r,t,32768,32768); expect_plain_left(&r);}
  assert(RobotCore_SetVelocity(&r,0,0,690));
  for(uint32_t t=700;t<=850;t+=10) {
    assert(RobotCore_SetVelocity(&r,0,0,t));
    tick(&r,t,32768,32768);
  }
  assert(RobotCore_SetVelocity(&r,-0.046f,0,850));
  for(uint32_t t=860;t<=980;t+=10) tick(&r,t,32768,32768);
  assert(r.duty_left< -0.115f && r.duty_right< -0.115f);
  assert(RobotCore_SetVelocity(&r,0.046f,0,980)); /* Nonzero reversal must not rearm. */
  for(uint32_t t=990;t<=1120;t+=10) {tick(&r,t,32768,32768); expect_plain_left(&r);}
}
static void test_start_assist_stop_paths_and_guards(void)
{
  RobotConfig c=config();RobotCore r;
  for(int stop=0;stop<4;++stop) {
    assist_ready(&r,c);
    assert(RobotCore_SetVelocityLease(&r,0.060f,0,160,140));
    for(uint32_t t=170;t<=290;t+=10) tick(&r,t,32768,32768);
    assert(r.duty_left>0.115f && r.duty_right>0.115f);
    if(stop==0) assert(RobotCore_SetVelocity(&r,0,0,290));
    if(stop==1) assert(RobotCore_Enable(&r,0));
    if(stop==2) RobotCore_LatchFault(&r,ROBOT_FAULT_ESTOP);
    if(stop==3) {tick(&r,300,32768,32768); assert(r.timed_out && !r.enabled);}
    assert(r.duty_left==0 && r.duty_right==0 && r.target_left==0 && r.target_right==0);
  }
  assist_ready(&r,c);
  tick(&r,170,32769,32768); /* Recently moved while uncommanded. */
  assert(RobotCore_SetVelocity(&r,0.046f,0,170));
  for(uint32_t t=180;t<=300;t+=10) {tick(&r,t,32769,32768); expect_plain_left(&r);}
  assist_ready(&r,c);
  assert(RobotCore_SetVelocity(&r,0.090f,0,160));
  for(uint32_t t=170;t<=290;t+=10) {tick(&r,t,32768,32768); expect_plain_left(&r);}
  assist_ready(&r,c);
  assert(RobotCore_SetVelocity(&r,0.065f,0.50f,160)); /* Fast outer wheel disables the assist entirely. */
  for(uint32_t t=170;t<=290;t+=10) {tick(&r,t,32768,32768); expect_plain_left(&r);}
  c.max_duty=0.080f;
  assist_ready(&r,c);
  assert(RobotCore_SetVelocity(&r,0.046f,0,160));
  for(uint32_t t=170;t<=290;t+=10) {tick(&r,t,32768,32768); assert(r.duty_left<=0.080001f && r.duty_right<=0.080001f);}
  assert(r.duty_left>0.079f && r.duty_right>0.079f);
}
#endif

int main(void)
{
  test_protocol(); test_ring(); test_pid(); test_core(); test_closed_loop_simulation();test_gateway_lease_and_fusion();
#if ROBOT_START_ASSIST_ENABLED
  test_calibrated_right_forward_ceiling();
  test_start_assist_wheel_exit_and_reverse();
  test_left_turn_handoff_trace();
  test_left60_start_assist_floor();
  test_left60_handoff_after_first_counts();
  test_left_turn_transfer_cancellation();
  test_straight_90_always_plain_pi();
  test_turn_breakaway_pulse();
  test_turn_recovery();
  test_demo_low_speed_turn_floor();
  puts("PASS: two-way low-speed turn compensation, motion release and stop guards");
  puts("PASS: left-turn handoff continuity, release guards, and unchanged straight PI");
  test_start_assist_timeout_and_rearming();
  test_start_assist_stop_paths_and_guards();
  puts("PASS: low-speed start assist bounds, per-wheel feedback, single shot, and stop paths");
#endif
  puts("PASS: parser/fuzz, SPSC wrap, PID, kinematics/odometry, timeout, estop, stall, battery, simulation");
  return 0;
}

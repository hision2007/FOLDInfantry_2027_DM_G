// Extracted production manual/Pitch functions; no IMU or Yaw handshake mocks.
#include "alg_yaw_velocity.h"
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#define M_PI 3.14159265358979323846
static float g_yaw_pending_mouse_delta,requested;
static struct {struct{int ch1,sw1,sw2;}rocker;}g_dt7_object;
static uint32_t tick=7000,remote_tick=7000,masked;
#define osKernelGetTickCount() tick
#define __get_PRIMASK() masked
#define __disable_irq() (masked=1)
#define __enable_irq() (masked=0)
#define Dt7FrameCount() 1U
#define Dt7LastUpdateTick() remote_tick
#define StandardGimbalYawRateCommand() requested
#define SwitchIsDown(x) ((x)==2)
#define SwitchIsMid(x) ((x)==3)
#define SwitchIsUp(x) ((x)==1)
#define StandardPitchEnable() ((void)0)
#define FdcanTransmit(...) ((void)0)
#define DmMotorPackMit(motor, data) ((void)(motor), (void)(data))
enum{kStandardDt7OfflineTimeoutMs=100,kStandardDmFeedbackTimeoutMs=500,
 kStandardDmEnableBootWindowMs=1000,kStandardDmEnableRetryPeriodMs=100,
 kStandardGimbalPeriodMs=2,kStandardChassisPeriodMs=2,kStandardChassisLinkDivider=5};
static const float kStandardGimbalYawMaxOmegaRadps=3;
typedef struct{struct{float angle,given_angle,given_omega,given_torque;uint8_t error_code;}state;}DmMotor;
typedef enum{kStandardPitchModeIdle,kStandardPitchModeFoldingAlign,kStandardPitchModeFolding,
 kStandardPitchModeFolded,kStandardPitchModeUnfolding,kStandardPitchModeUnfolded}StandardPitchMode;
static StandardPitchMode g_standard_pitch_mode;
static DmMotor g_standard_pitch_p1,g_standard_pitch_p2;
static uint32_t g_standard_pitch_p1_last_rx_tick,g_standard_pitch_p2_last_rx_tick,
 g_standard_pitch_start_tick,g_standard_pitch_last_enable_tick,g_standard_pitch_step_start_tick;
static bool g_standard_pitch_switch_armed,g_standard_pitch_hold_prev,
 g_standard_pitch_hold_latched,
 g_standard_pitch_initialized,g_standard_pitch_transition_fault;
static float g_standard_pitch_p1_cmd,g_standard_pitch_p2_cmd,g_standard_pitch_transition_progress;
static float g_standard_pitch_transition_velocity,g_standard_pitch_transition_start_p1,
 g_standard_pitch_transition_start_p2;
static bool g_standard_fold_align_active,g_standard_fold_align_initialized,
 g_standard_fold_align_detected;
static uint32_t g_standard_fold_align_start_tick,g_standard_fold_align_duration_ms;
static float g_standard_fold_align_start_rel,g_standard_fold_align_delta_rel,
 g_standard_fold_align_commanded_delta;
static uint32_t g_standard_fold_align_last_command_tick;
static const float g_standard_pitch_p1_folded=1.65f,g_standard_pitch_p1_unfolded=3.17f,
 g_standard_pitch_p2_collinear=-2.259f,g_standard_pitch_p2_forward=-0.734f,
 g_standard_pitch_p2_up_limit=-2.227f,g_standard_pitch_p2_down_limit=-0.289f,
 kStandardPitchModeMaxRateRadps=1.2f,kStandardPitchModeAccelRadps2=2.5f,
 kStandardPitchStickDeadband=0.05f,
 kStandardPitchStickRateMaxRadps=1.5f,kStandardPitchModeToleranceRad=0.05f;
static const uint32_t kStandardPitchModeTimeoutMs=15000;
#include "gimbal_functions.h"

static void TestPitchTrapezoidProfile(void) {
  float pos=0.0f,vel=0.0f;
  int steps=0,decel_steps=0;
  float max_step=0.0f,last_step=0.0f;
  while(pos<1.0f && steps<10000){
    float before_pos=pos,before_vel=vel;
    pos=StandardPitchTrapezoidStep(&pos,&vel,1.0f,0.8f,1.5f,0.002f);
    assert(pos>=before_pos && pos<=1.0f);
    assert(fabsf(vel-before_vel)<=1.5f*0.002f+1e-5f);
    assert(vel>=-1e-6f && vel<=0.8f+1e-5f);
    float step=pos-before_pos;
    if(step>max_step)max_step=step;
    if(vel<0.05f)decel_steps++;
    last_step=step;
    steps++;
  }
  assert(pos==1.0f && vel==0.0f && steps<5000);
  assert(max_step<=0.8f*0.002f+1e-5f && max_step>0.7f*0.002f);
  assert(last_step<max_step*0.25f); // slow approach at end
  assert(decel_steps>20);

  // Triangular profile for short distance: never overshoots target, ends at rest.
  float p2=0.0f,v2=0.0f;
  for(int i=0;i<5000 && p2<0.05f;i++){
    float before_pos=p2,before_vel=v2;
    p2=StandardPitchTrapezoidStep(&p2,&v2,0.05f,0.8f,1.5f,0.002f);
    assert(p2>=before_pos && p2<=0.05f+1e-6f);
    assert(fabsf(v2-before_vel)<=1.5f*0.002f+1e-5f);
    assert(v2<=sqrtf(2.0f*1.5f*0.05f)+1e-3f);
  }
  assert(fabsf(p2-0.05f)<1e-6f && v2==0.0f);

  // Invalid input fails safe.
  float bad_pos=NAN,bad_vel=1.0f;
  StandardPitchTrapezoidStep(&bad_pos,&bad_vel,1.0f,0.8f,1.5f,0.002f);
  assert(bad_vel==0.0f);
  puts("PASS: pitch trapezoid velocity profile accelerates, cruises and slows to rest");
}

static void TestPitchStateMachineSmooth(void) {
  tick=20000U;remote_tick=tick;
  g_dt7_object.rocker.sw2=3;
  g_standard_pitch_p1_last_rx_tick=tick;
  g_standard_pitch_p2_last_rx_tick=tick;
  g_standard_pitch_p1.state.error_code=1U;
  g_standard_pitch_p2.state.error_code=1U;
  g_standard_pitch_start_tick=tick;
  g_standard_pitch_last_enable_tick=tick;
  g_standard_pitch_step_start_tick=tick;
  g_standard_pitch_initialized=true;
  g_standard_pitch_switch_armed=true;
  g_standard_pitch_hold_prev=false;
  g_standard_pitch_hold_latched=false;
  g_standard_pitch_transition_fault=false;
  g_standard_pitch_transition_velocity=0.0f;
  g_standard_pitch_mode=kStandardPitchModeUnfolded;
  g_standard_pitch_p1_cmd=g_standard_pitch_p1_unfolded;
  g_standard_pitch_p2_cmd=g_standard_pitch_p2_forward;
  g_standard_pitch_p1.state.angle=g_standard_pitch_p1_unfolded;
  g_standard_pitch_p2.state.angle=g_standard_pitch_p2_forward;
  g_standard_fold_align_active=false;g_standard_fold_align_initialized=false;
  g_dt7_object.rocker.sw1=2; // SW1 down -> FoldingAlign -> Folding
  int steps=0;
  for(;steps<6000;steps++){
    tick+=2U;remote_tick=tick;
    g_standard_pitch_p1_last_rx_tick=tick;
    g_standard_pitch_p2_last_rx_tick=tick;
    g_standard_pitch_p1.state.angle=g_standard_pitch_p1_cmd;
    g_standard_pitch_p2.state.angle=g_standard_pitch_p2_cmd;
    float old_p1=g_standard_pitch_p1_cmd,old_p2=g_standard_pitch_p2_cmd;
    StandardGimbalPitchUpdate();
    assert(fabsf(g_standard_pitch_p1_cmd-old_p1)<=
           kStandardPitchModeMaxRateRadps*0.002f+1e-4f);
    assert(fabsf(g_standard_pitch_p2_cmd-old_p2)<=
           kStandardPitchModeMaxRateRadps*0.002f+1e-4f);
    if(g_standard_pitch_mode==kStandardPitchModeFoldingAlign && steps==0){
      assert(g_standard_fold_align_active);
    }
    if(g_standard_pitch_mode==kStandardPitchModeFolded)break;
  }
  assert(g_standard_pitch_mode==kStandardPitchModeFolded);
  assert(g_standard_fold_align_active); // Chassis 任务到位后释放
  assert(fabsf(g_standard_pitch_p1_cmd-g_standard_pitch_p1_folded)<0.01f);
  assert(fabsf(g_standard_pitch_p2_cmd-g_standard_pitch_p2_collinear)<0.01f);
  assert(steps>200 && steps<4000);
  // SW1 mid -> unfold back to forward/unfolded with smooth commands.
  g_dt7_object.rocker.sw1=3;
  steps=0;
  for(;steps<6000;steps++){
    tick+=2U;remote_tick=tick;
    g_standard_pitch_p1_last_rx_tick=tick;
    g_standard_pitch_p2_last_rx_tick=tick;
    g_standard_pitch_p1.state.angle=g_standard_pitch_p1_cmd;
    g_standard_pitch_p2.state.angle=g_standard_pitch_p2_cmd;
    float old_p1=g_standard_pitch_p1_cmd,old_p2=g_standard_pitch_p2_cmd;
    StandardGimbalPitchUpdate();
    assert(fabsf(g_standard_pitch_p1_cmd-old_p1)<=
           kStandardPitchModeMaxRateRadps*0.002f+1e-4f);
    assert(fabsf(g_standard_pitch_p2_cmd-old_p2)<=
           kStandardPitchModeMaxRateRadps*0.002f+1e-4f);
    if(g_standard_pitch_mode==kStandardPitchModeUnfolded)break;
  }
  assert(g_standard_pitch_mode==kStandardPitchModeUnfolded);
  assert(fabsf(g_standard_pitch_p1_cmd-g_standard_pitch_p1_unfolded)<0.01f);
  assert(fabsf(g_standard_pitch_p2_cmd-g_standard_pitch_p2_forward)<0.01f);
  assert(steps>200 && steps<4000);
  assert(!g_standard_fold_align_active);

  // Interrupting fold (SW1 mid) aborts chassis alignment state.
  tick=30000U;remote_tick=tick;
  g_standard_pitch_p1_last_rx_tick=tick;g_standard_pitch_p2_last_rx_tick=tick;
  g_standard_pitch_p1.state.error_code=1U;g_standard_pitch_p2.state.error_code=1U;
  g_standard_pitch_start_tick=tick;g_standard_pitch_last_enable_tick=tick;
  g_standard_pitch_step_start_tick=tick;
  g_standard_pitch_initialized=true;g_standard_pitch_switch_armed=true;
  g_standard_pitch_hold_prev=false;g_standard_pitch_hold_latched=false;
  g_standard_pitch_transition_velocity=0.0f;
  g_standard_pitch_mode=kStandardPitchModeUnfolded;
  g_standard_pitch_p1_cmd=g_standard_pitch_p1_unfolded;
  g_standard_pitch_p2_cmd=g_standard_pitch_p2_up_limit;
  g_standard_pitch_p1.state.angle=g_standard_pitch_p1_unfolded;
  g_standard_pitch_p2.state.angle=g_standard_pitch_p2_up_limit;
  g_dt7_object.rocker.sw2=3;g_dt7_object.rocker.sw1=2;
  tick+=2U;remote_tick=tick;
  g_standard_pitch_p1_last_rx_tick=tick;g_standard_pitch_p2_last_rx_tick=tick;
  StandardGimbalPitchUpdate();
  assert(g_standard_pitch_mode==kStandardPitchModeFoldingAlign && g_standard_fold_align_active);
  g_dt7_object.rocker.sw1=3;
  tick+=2U;remote_tick=tick;
  g_standard_pitch_p1_last_rx_tick=tick;g_standard_pitch_p2_last_rx_tick=tick;
  StandardGimbalPitchUpdate();
  assert(g_standard_pitch_mode==kStandardPitchModeUnfolding && !g_standard_fold_align_active);
  puts("PASS: pitch fold/unfold state machine reaches endpoints with bounded smooth steps and fold-align lifecycle");

  // SW2 down = vehicle stop: pitch holds actual angle and disarms mode.
  tick=40000U;remote_tick=tick;
  g_standard_pitch_p1_last_rx_tick=tick;
  g_standard_pitch_p2_last_rx_tick=tick;
  g_standard_pitch_p1.state.error_code=1U;
  g_standard_pitch_p2.state.error_code=1U;
  g_standard_pitch_initialized=true;
  g_standard_pitch_switch_armed=true;
  g_standard_pitch_mode=kStandardPitchModeUnfolding;
  g_standard_pitch_transition_progress=0.5f;
  g_standard_pitch_transition_velocity=0.5f;
  g_standard_pitch_p1_cmd=2.4f;
  g_standard_pitch_p2_cmd=-1.5f;
  g_standard_pitch_p1.state.angle=2.3f;
  g_standard_pitch_p2.state.angle=-1.4f;
  g_standard_pitch_hold_latched=false;
  g_dt7_object.rocker.sw2=2; // down = stop
  g_dt7_object.rocker.sw1=3;
  StandardGimbalPitchUpdate();
  assert(g_standard_pitch_mode==kStandardPitchModeIdle);
  assert(!g_standard_pitch_switch_armed);
  assert(g_standard_pitch_p1_cmd==2.3f && g_standard_pitch_p2_cmd==-1.4f);
  assert(g_standard_pitch_p1.state.given_angle==2.3f &&
         g_standard_pitch_p2.state.given_angle==-1.4f);
  // 锁存目标固定：外部实际角变化时仍保持原目标，由 MIT kp/kd 主动锁住。
  tick+=2U;remote_tick=tick;
  g_standard_pitch_p1_last_rx_tick=tick;g_standard_pitch_p2_last_rx_tick=tick;
  g_standard_pitch_p1.state.angle=2.1f;
  g_standard_pitch_p2.state.angle=-1.6f;
  StandardGimbalPitchUpdate();
  assert(g_standard_pitch_mode==kStandardPitchModeIdle);
  assert(g_standard_pitch_p1_cmd==2.3f && g_standard_pitch_p2_cmd==-1.4f);
  assert(g_standard_pitch_p1.state.given_angle==2.3f &&
         g_standard_pitch_p2.state.given_angle==-1.4f);

  // DT7 掉线（无遥控器/无指令）同样锁存一次并保持，不跟随实测角。
  tick=50000U;remote_tick=tick-200U;
  g_standard_pitch_p1_last_rx_tick=tick;g_standard_pitch_p2_last_rx_tick=tick;
  g_standard_pitch_p1.state.error_code=1U;g_standard_pitch_p2.state.error_code=1U;
  g_standard_pitch_initialized=true;g_standard_pitch_hold_latched=false;
  g_standard_pitch_mode=kStandardPitchModeUnfolded;
  g_standard_pitch_p1.state.angle=1.2f;g_standard_pitch_p2.state.angle=-0.8f;
  g_dt7_object.rocker.sw1=3;g_dt7_object.rocker.sw2=3;
  StandardGimbalPitchUpdate();
  assert(g_standard_pitch_mode==kStandardPitchModeIdle);
  assert(g_standard_pitch_p1_cmd==1.2f && g_standard_pitch_p2_cmd==-0.8f);
  assert(g_standard_pitch_p1.state.given_angle==1.2f &&
         g_standard_pitch_p2.state.given_angle==-0.8f);
  tick+=2U;remote_tick=tick-200U;
  g_standard_pitch_p1_last_rx_tick=tick;g_standard_pitch_p2_last_rx_tick=tick;
  g_standard_pitch_p1.state.angle=1.0f;g_standard_pitch_p2.state.angle=-0.7f;
  StandardGimbalPitchUpdate();
  assert(g_standard_pitch_p1_cmd==1.2f && g_standard_pitch_p2_cmd==-0.8f);
  assert(g_standard_pitch_p1.state.given_angle==1.2f &&
         g_standard_pitch_p2.state.given_angle==-0.8f);
  g_dt7_object.rocker.sw2=3;
  puts("PASS: SW2 down / DT7 offline latches and actively holds P1/P2");
}

int main(void){
  // No sensor/telemetry object exists here: direct manual control cannot read it.
  g_standard_pitch_mode=kStandardPitchModeUnfolded;
  requested=2;assert(StandardManualYawRate()==2);
  requested=-2;assert(StandardManualYawRate()==-2);
  requested=0;assert(StandardManualYawRate()==0);
  requested=20;assert(StandardManualYawRate()==3);
  requested=0;g_yaw_pending_mouse_delta=0.005f;
  assert(fabsf(StandardManualYawRate()-0.5f)<1e-6f && g_yaw_pending_mouse_delta==0);
  masked=1;requested=1;assert(StandardManualYawRate()==1 && masked==1);masked=0;
  for(int mode=0;mode<5;mode++){
    g_standard_pitch_mode=(StandardPitchMode)mode;g_yaw_pending_mouse_delta=0.1f;
    assert(StandardManualYawRate()==0 && g_yaw_pending_mouse_delta==0);
  }
  for(int n=0;n<4;n++){
    g_standard_pitch_p1_last_rx_tick=g_standard_pitch_p2_last_rx_tick=tick;
    g_standard_pitch_p1.state.error_code=g_standard_pitch_p2.state.error_code=1;
    g_standard_pitch_mode=kStandardPitchModeUnfolded;
    g_standard_pitch_initialized=g_standard_pitch_switch_armed=true;g_dt7_object.rocker.sw1=3;
    if(n==0)g_standard_pitch_p1_last_rx_tick=tick-501;
    if(n==1)g_standard_pitch_p2_last_rx_tick=tick-501;
    if(n==2)g_standard_pitch_p1.state.error_code=0;
    if(n==3)g_standard_pitch_p2.state.error_code=10;
    StandardGimbalPitchUpdate();
    assert(!StandardPitchYawAllowed() && !g_standard_pitch_initialized && !g_standard_pitch_switch_armed);
    g_standard_pitch_p1_last_rx_tick=g_standard_pitch_p2_last_rx_tick=tick;
    g_standard_pitch_p1.state.error_code=g_standard_pitch_p2.state.error_code=1;
    g_standard_pitch_p1.state.angle=1.1f;g_standard_pitch_p2.state.angle=-1.2f;
    StandardGimbalPitchUpdate();
    assert(!StandardPitchYawAllowed() && g_standard_pitch_p1_cmd==1.1f && g_standard_pitch_p2_cmd==-1.2f);
  }
  puts("PASS: direct stick velocity without IMU/handshake, unfolded-only, mouse input, Pitch feedback recovery");
  TestPitchTrapezoidProfile();
  TestPitchStateMachineSmooth();
}

// Actual sender, including the direct manual helper; peripherals mocked only.
#include "app_chassis_link.h"
#include "alg_gimbal_translation.h"
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
static struct {bool is_gimbal_initialized;struct {bool imu_ready;
  float yaw_angle,yaw_command_rate;GimbalTranslationHeading translation_heading;}gimbal;}g_standard;
static struct {struct {int16_t ch2,ch3;}rocker;struct {int w,a,s,d;}key;}g_dt7_object;
static bool online,c_ready,motor_online,yaw_fault,preempt,stop,spin;
static uint8_t yaw_error_code=1U;
static uint32_t masked,tick=1000U;
static float tx_x,tx_y,tx_yaw,tx_wz,chassis_yaw_request,requested=1.25f,g_yaw_pending_mouse_delta;
static float fb_angle;
static bool tx_field,tx_gimbal,tx_enable,tx_spin,tx_world_hold;
enum {kStandardChassisLinkDivider=5,kStandardChassisPeriodMs=2,
 kStandardPitchModeIdle=0,kStandardPitchModeFoldingAlign=1,
 kStandardPitchModeFolding=2,kStandardPitchModeFolded=3,kStandardPitchModeUnfolded=5};
static int g_standard_pitch_mode=kStandardPitchModeUnfolded;
static bool g_standard_fold_align_active,g_standard_fold_align_initialized,
 g_standard_fold_align_detected;
static uint32_t g_standard_fold_align_start_tick,g_standard_fold_align_duration_ms;
static float g_standard_fold_align_start_rel,g_standard_fold_align_delta_rel,
 g_standard_fold_align_commanded_delta,g_standard_fold_align_rel_per_wz_sign=1.0f;
static uint32_t g_standard_fold_align_last_command_tick;
static const float kStandardFoldReferenceYawRad=2.589119f,kStandardFoldAlignKp=8.0f,
 kStandardFoldChassisMaxOmegaRadps=7.0f,kStandardFoldChassisMaxAlphaRadps2=28.0f,
 kStandardFoldAlignDoneToleranceRad=0.02f;
static const uint32_t kStandardFoldAlignSettleTimeoutMs=2000U;
#include "gimbal_translation_config.h" // actual production installation sign
static const float kStandardMaxOmegaRadps=10,
 kStandardGimbalYawWorldOffsetRad=0,kStandardGimbalYawMaxOmegaRadps=3;
#define osKernelGetTickCount() tick
#define __get_PRIMASK() masked
#define __disable_irq() (masked=1)
#define __enable_irq() (masked=0)
#define StandardIsUnitTestMode() false
#define StandardChassisYawRateCommand() chassis_yaw_request
#define StandardGimbalYawRateCommand() requested
#define StandardAutoSpinIsEnabled() spin
static bool SafeMode(void) {
  if(preempt) {g_standard.gimbal.translation_heading.available=!g_standard.gimbal.translation_heading.available;g_standard.gimbal.translation_heading.angle=0;preempt=false;}
  return stop;
}
#define StandardIsSafeMode SafeMode
static bool Feedback(ChassisYawFeedback *out){*out=(ChassisYawFeedback){
    .angle=fb_angle,.chassis_imu_ready=c_ready,.motor_feedback_online=motor_online,
    .fault_latched=yaw_fault,.error_code=yaw_error_code};return online;}
#define ChassisLinkGetYawFeedback Feedback
void ChassisLinkSendCommand(float x,float y,float wz,bool enable,bool spin,bool field,bool gimbal) {
  tx_wz=wz;tx_enable=enable;tx_spin=spin;tx_x=x;tx_y=y;tx_field=field;tx_gimbal=gimbal;
}
void ChassisLinkSendYawCommand(float rate, bool world_hold) {tx_yaw=rate;tx_world_hold=world_hold;}
#include "gimbal_publication.h"
static void Frame(void) {for(int i=0;i<5;i++)ChassisTaskLoop();}

static void TestFoldAlignment(void) {
  const float target=kStandardFoldReferenceYawRad;
  const float deltas[]={0.8f,-0.8f,0.02f,-0.01f,0.005f,-0.005f,0.0f};
  for(int idx=0;idx<2;idx++){
    float plant_sign=idx==0?1.0f:-1.0f;
    for(unsigned di=0;di<sizeof(deltas)/sizeof(deltas[0]);di++){
      float rel=StandardWrapPi(target-deltas[di]);
      g_standard_fold_align_active=true;
      g_standard_fold_align_initialized=false;
      g_standard_fold_align_detected=false;
      g_standard_fold_align_start_tick=1000U;
      g_standard_fold_align_duration_ms=2000U;
      g_standard_fold_align_start_rel=0.0f;
      g_standard_fold_align_delta_rel=0.0f;
      g_standard_fold_align_commanded_delta=0.0f;
      g_standard_fold_align_last_command_tick=1000U;
      g_standard_fold_align_rel_per_wz_sign=1.0f;
      g_standard_pitch_mode=kStandardPitchModeFoldingAlign;
      bool saw_motion=false;
      for(uint32_t t=0U;t<=2800U;t+=10U){
        float wz=0.0f;
        assert(StandardFoldAlignChassisCommand(rel,true,1000U+t,&wz));
        assert(fabsf(wz)<=kStandardFoldChassisMaxOmegaRadps/10.0f+1e-4f);
        if(fabsf(wz)>1e-4f)saw_motion=true;
        rel=StandardWrapPi(rel+plant_sign*wz*10.0f*0.01f);
      }
      if(fabsf(deltas[di])>0.005f)assert(saw_motion);
      // Sign is self-detected even when plant sign opposes the default assumption.
      assert(fabsf(StandardWrapPi(target-rel))<0.03f);
      g_standard_pitch_mode=kStandardPitchModeFolded;
      float wz=1.0f;
      assert(!StandardFoldAlignChassisCommand(rel,true,4000U,&wz));
      assert(wz==0.0f && !g_standard_fold_align_active);
    }
  }
  // Missing encoder feedback aborts without commanding motion.
  g_standard_fold_align_active=true;g_standard_fold_align_initialized=false;
  g_standard_pitch_mode=kStandardPitchModeFoldingAlign;
  float wz=1.0f;
  assert(!StandardFoldAlignChassisCommand(0.0f,false,1000U,&wz));
  assert(wz==0.0f && !g_standard_fold_align_active);
  // ChassisTaskLoop fold override: zero translation/spin/yaw and world_hold=true.
  online=true;c_ready=true;motor_online=true;yaw_fault=false;yaw_error_code=1U;
  g_standard.is_gimbal_initialized=true;
  g_dt7_object.rocker.ch3=-330;chassis_yaw_request=2.5f;spin=true;
  fb_angle=target-1.0f;
  g_standard_fold_align_active=true;g_standard_fold_align_initialized=false;
  g_standard_fold_align_detected=false;g_standard_fold_align_start_tick=1000U;
  g_standard_fold_align_duration_ms=2000U;
  g_standard_fold_align_commanded_delta=0.0f;
  g_standard_fold_align_last_command_tick=1000U;
  g_standard_pitch_mode=kStandardPitchModeFoldingAlign;
  tick=1200U;Frame();
  assert(tx_enable && tx_world_hold && !tx_spin && tx_x==0.0f && tx_y==0.0f && tx_yaw==0.0f);
  assert(fabsf(tx_wz)>1e-4f && fabsf(tx_wz)<=kStandardFoldChassisMaxOmegaRadps/10.0f+1e-4f);
  fb_angle=target;tick=2200U;
  g_standard_pitch_mode=kStandardPitchModeFolded;
  Frame();assert(!tx_world_hold);
  puts("PASS: fold chassis alignment timed profile, sign self-check, abort and world_hold override");
}
int main(void) {
  g_standard.is_gimbal_initialized=true;g_dt7_object.rocker.ch3=-330;
  // Reflect only remote lateral input, then rotate translation +90 degrees.
  // Before a readable heading, the SAME alignment applies to body fallback.
  online=c_ready=true;motor_online=false;g_standard.gimbal.translation_heading.available=false;
  Frame();assert(fabsf(tx_x)<1e-6f && fabsf(tx_y-0.5f)<1e-6f && !tx_field && !tx_gimbal);
  for(int n=0;n<8;n++) {
    online=n&1;c_ready=n&2;g_standard.gimbal.translation_heading.available=n&4;
    g_standard.gimbal.translation_heading.angle=1.5707963268f;Frame();
    // Raw G +90 -> projected +90 (calibrated CCW-positive), which adds to
    // the fixed operand-axis +90 and points the command along -X.
    float x=n==7?-0.5f:0.0f,y=n==7?0.0f:0.5f;
    assert(fabsf(tx_x-x)<1e-6f && fabsf(tx_y-y)<1e-6f);
    assert(tx_field==(n==7) && !tx_gimbal);
    assert(tx_yaw==1.25f); // both IMUs and all return telemetry may be absent
  }
  online=c_ready=true;g_standard.gimbal.translation_heading.available=true;
  g_standard.gimbal.translation_heading.angle=1.5707963268f;preempt=true;Frame();
  assert(tx_field && fabsf(tx_x+0.5f)<1e-6f && fabsf(tx_y)<1e-6f);
  g_standard.gimbal.translation_heading.available=false;preempt=true;Frame();
  assert(!tx_field && tx_x==0 && tx_y==0.5f && tx_yaw==1.25f);
  // Calibrated G yaw is CCW-positive in the same frame as C.
  g_standard.gimbal.translation_heading.available=true;g_standard.gimbal.translation_heading.angle=-1.5707963268f;Frame();
  assert(tx_field && fabsf(tx_x-0.5f)<1e-6f && fabsf(tx_y)<1e-6f);
  g_standard.gimbal.translation_heading.angle=3.1415926536f;Frame();
  assert(tx_field && fabsf(tx_x)<1e-6f && fabsf(tx_y+0.5f)<1e-6f);
  g_standard.gimbal.translation_heading.angle=0;chassis_yaw_request=2.5f;spin=true;Frame();
  assert(tx_field && tx_x==0 && tx_y==0.5f && tx_wz==0.25f && tx_spin && tx_enable && tx_yaw==1.25f);
  chassis_yaw_request=0;spin=false;
  g_standard.gimbal.translation_heading.angle=NAN;Frame();
  assert(!tx_field && tx_x==0 && tx_y==0.5f && tx_yaw==1.25f);
  // The startup state may last for minutes or forever: input must survive.
  online=c_ready=true;g_standard.gimbal.translation_heading.available=false;
  for(int i=0;i<3000;i++) {Frame();assert(!tx_field && tx_x==0 && tx_y==0.5f);}
  g_dt7_object.rocker.ch3=0;g_dt7_object.rocker.ch2=330;Frame();
  assert(!tx_field && tx_x==0.5f && tx_y==0);
  g_dt7_object.rocker.ch3=330;g_dt7_object.rocker.ch2=0;Frame();
  assert(!tx_field && tx_x==0 && tx_y==-0.5f);
  g_dt7_object.rocker.ch3=0;g_dt7_object.rocker.ch2=-330;Frame();
  assert(!tx_field && tx_x==-0.5f && tx_y==0);
  g_dt7_object.rocker.ch3=-660;g_dt7_object.rocker.ch2=660;Frame();
  assert(!tx_field && fabsf(tx_x-tx_y)<1e-6f && fabsf(hypotf(tx_x,tx_y)-1)<1e-6f);
  g_standard_pitch_mode=kStandardPitchModeIdle;spin=true;Frame();assert(tx_yaw==0);assert(!tx_spin);spin=false;
  g_standard_pitch_mode=kStandardPitchModeUnfolded;requested=-1;masked=1;Frame();
  assert(tx_yaw==-1 && masked==1);masked=0;
  stop=true;Frame();assert(tx_yaw==0 && !tx_enable && !tx_world_hold);
  stop=false;requested=0;Frame();assert(tx_yaw==0);
  // Encoder-priority selection: valid motor feedback takes precedence over dual-IMU even if G IMU = 90 deg or C IMU offline.
  g_dt7_object.rocker.ch3=-330;g_dt7_object.rocker.ch2=0;
  online=true;motor_online=true;yaw_fault=false;yaw_error_code=1U;c_ready=false;
  g_standard.gimbal.translation_heading.available=true;
  g_standard.gimbal.translation_heading.angle=1.5707963268f;
  Frame();assert(tx_gimbal && !tx_field && fabsf(tx_x)<1e-6f && fabsf(tx_y-0.5f)<1e-6f);
  yaw_error_code=0U;c_ready=true;Frame();
  assert(tx_gimbal && !tx_field && fabsf(tx_x)<1e-6f && fabsf(tx_y-0.5f)<1e-6f);
  // Fault/error_code>=8/motor offline falls back cleanly to dual-IMU.
  yaw_error_code=8U;Frame();assert(!tx_gimbal && tx_field && fabsf(tx_x+0.5f)<1e-6f && fabsf(tx_y)<1e-6f);
  yaw_error_code=1U;yaw_fault=true;Frame();assert(!tx_gimbal && tx_field);
  yaw_fault=false;motor_online=false;c_ready=false;Frame();
  assert(!tx_gimbal && !tx_field && fabsf(tx_x)<1e-6f && fabsf(tx_y-0.5f)<1e-6f);
  TestFoldAlignment();
  puts("PASS: encoder-priority gimbal-relative mode, fallback to dual-IMU/body, and remote lateral inversion then +90 translation");
}

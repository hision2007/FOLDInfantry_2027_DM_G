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
static uint32_t masked;
static float tx_x,tx_y,tx_yaw,tx_wz,chassis_yaw_request,requested=1.25f,g_yaw_pending_mouse_delta;
static bool tx_field,tx_gimbal,tx_enable,tx_spin;
enum {kStandardChassisLinkDivider=5,kStandardChassisPeriodMs=2,
 kStandardPitchModeIdle=0,kStandardPitchModeUnfolded=5};
static int g_standard_pitch_mode=kStandardPitchModeUnfolded;
#include "gimbal_translation_config.h" // actual production installation sign
static const float kStandardMaxOmegaRadps=10,
 kStandardGimbalYawWorldOffsetRad=0,kStandardGimbalYawMaxOmegaRadps=3;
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
    .chassis_imu_ready=c_ready,.motor_feedback_online=motor_online,
    .fault_latched=yaw_fault,.error_code=yaw_error_code};return online;}
#define ChassisLinkGetYawFeedback Feedback
void ChassisLinkSendCommand(float x,float y,float wz,bool enable,bool spin,bool field,bool gimbal) {
  tx_wz=wz;tx_enable=enable;tx_spin=spin;tx_x=x;tx_y=y;tx_field=field;tx_gimbal=gimbal;
}
void ChassisLinkSendYawCommand(float rate) {tx_yaw=rate;}
#include "gimbal_publication.h"
static void Frame(void) {for(int i=0;i<5;i++)ChassisTaskLoop();}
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
  g_standard_pitch_mode=kStandardPitchModeIdle;Frame();assert(tx_yaw==0);
  g_standard_pitch_mode=kStandardPitchModeUnfolded;requested=-1;masked=1;Frame();
  assert(tx_yaw==-1 && masked==1);masked=0;
  stop=true;Frame();assert(tx_yaw==0 && !tx_enable);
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
  puts("PASS: encoder-priority gimbal-relative mode, fallback to dual-IMU/body, and remote lateral inversion then +90 translation");
}

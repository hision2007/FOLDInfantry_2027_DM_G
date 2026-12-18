// Actual app update functions. G keeps its estimator; C has no calibration checks.
#include "dev_bmi088_yaw.h"
#include "bmi088_runtime_stub.h"
#include "alg_gimbal_translation.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static Bmi088Object g_bmi088;
static Bmi088YawObject g_imu_yaw;
static struct {struct {uint32_t imu_last_tick;float control_dt,yaw_angle,yaw_rate;
  Bmi088Status imu_status;bool imu_ready;GimbalTranslationHeading translation_heading;}gimbal;}g_standard;
static struct {uint32_t imu_last_tick;float control_dt,yaw_angle,yaw_rate;
  Bmi088Status imu_status;bool imu_ready;}g_chassis_app;
static Bmi088YawObject g_chassis_imu_yaw;
static uint32_t tick;
enum {kChassisImuGyroZAxis=2,kStandardImuGyroZAxis=2};
static const float kChassisImuYawRateSign=1,kStandardImuYawRateSign=1,
  kChassisImuYawRateScale=0.9988f;
#define osKernelGetTickCount() tick
#include "gimbal_imu_update.h"
#include "chassis_imu_update.h"
static void GStep(uint32_t dt) {
  tick+=dt;unsigned polls=g_imu_test.polls;StandardGimbalImuUpdate();
  assert(g_imu_test.polls-polls<=1);
  assert(g_standard.gimbal.imu_ready==g_imu_yaw.ready);
  if(!g_imu_yaw.ready)assert(g_standard.gimbal.yaw_rate==0);
  bool readable=g_imu_yaw.phase!=kBmi088YawReadFault &&
                g_imu_yaw.phase!=kBmi088YawTimingFault;
  assert(g_standard.gimbal.translation_heading.available==readable);
}
static void TestG(void) {
  tick=0;memset(&g_standard,0,sizeof(g_standard));
  Bmi088TestReset(&g_bmi088);Bmi088YawInit(&g_imu_yaw,tick,2,1);
  g_imu_test.gyro[0]=200;
  for(int i=0;i<2500;i++){GStep(2);assert(!g_imu_yaw.ready);}
  assert(g_imu_yaw.rejected_windows>3 && g_imu_test.heats==2500);
  g_imu_test.gyro[0]=10;
  for(int i=0;i<600 && !g_imu_yaw.ready;i++)GStep(2);
  assert(g_imu_yaw.ready);
  g_imu_test.read_ok=false;GStep(2);assert(!g_imu_yaw.ready);
  g_imu_test.read_ok=true;
  for(int i=0;i<600 && !g_imu_yaw.ready;i++)GStep(2);
  assert(g_imu_yaw.ready);
  GStep(100);assert(!g_imu_yaw.ready);
}
static void TestC(void) {
  tick=10000;memset(&g_chassis_app,0,sizeof(g_chassis_app));
  memset(&g_chassis_imu_yaw,0,sizeof(g_chassis_imu_yaw));
  Bmi088TestReset(&g_bmi088);g_chassis_app.imu_last_tick=tick;
  Bmi088YawInit(&g_chassis_imu_yaw,tick,kChassisImuGyroZAxis,
                kChassisImuYawRateSign);
  // Motion during startup must not be learned as gyro bias.
  g_imu_test.gyro[2]=200;
  for(int i=0;i<500;i++){
    tick+=2;ChassisImuUpdate();
    assert(!g_chassis_app.imu_ready && g_chassis_app.yaw_rate==0.0f);
  }
  assert(g_imu_test.polls==500 && g_imu_test.heats==500 &&
         g_imu_test.commits==0);
  assert(fabsf(g_chassis_app.control_dt-0.002f)<1e-7f);
  // Stationary window: default raw z bias 11 -> 0.011 rad/s must be learned.
  g_imu_test.gyro[2]=11;
  for(int i=0;i<600 && !g_chassis_app.imu_ready;i++){
    tick+=2;ChassisImuUpdate();
  }
  assert(g_chassis_app.imu_ready && g_imu_test.commits==1);
  assert(fabsf(g_bmi088.gyro_offset[2]-0.011f)<1e-5f);
  assert(fabsf(g_chassis_app.yaw_rate)<1e-6f);
  float angle0=g_chassis_app.yaw_angle;
  // True motion is measured with calibrated bias subtracted; no re-learning.
  g_imu_test.gyro[2]=111;
  for(int i=0;i<50;i++){tick+=2;ChassisImuUpdate();assert(g_chassis_app.imu_ready);}
  assert(fabsf(g_chassis_app.yaw_rate-0.1f*kChassisImuYawRateScale)<1e-6f);
  assert(fabsf(g_chassis_app.yaw_angle-angle0-0.01f)<1e-4f);
  assert(g_imu_test.commits==1);
  // Read fault pauses heater, clears ready and rate; recovery needs a new window.
  g_imu_test.read_ok=false;tick+=2;ChassisImuUpdate();
  assert(!g_chassis_app.imu_ready && g_chassis_app.yaw_rate==0.0f &&
         g_imu_test.pauses>=1);
  g_imu_test.read_ok=true;g_imu_test.gyro[2]=11;
  for(int i=0;i<600 && !g_chassis_app.imu_ready;i++){
    tick+=2;ChassisImuUpdate();
  }
  assert(g_chassis_app.imu_ready);
}
int main(void) {
  TestG();TestC();
  puts("PASS: G estimator remains independent; C calibrates stationary gyro bias, subtracts it from small-spin hold, rejects motion windows and recovers from read faults");
}

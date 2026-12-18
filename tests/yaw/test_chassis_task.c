// Extracted production task + actual DM packer. Only clock/link/peripherals mocked.
#include "alg_yaw_encoder.h"
#include "alg_yaw_velocity.h"
#include "alg_gimbal_translation.h"
#include "dev_dm_motor.h"
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
typedef struct {struct {float given_omega,given_current;struct {float error_sum;}speed_loop;}state;} TestWheel;
static struct {DmMotor yaw;YawEncoder yaw_encoder;TestWheel wheel[4];uint32_t yaw_last_rx_tick,yaw_reenable_tick;
  bool yaw_encoder_zeroed,yaw_fault_latched,imu_ready;float yaw_rate,yaw_angle,control_dt;}g_chassis_app;
typedef struct {bool enable,auto_spin,field_relative,gimbal_relative;float vx,vy,wz;} ChassisCommand;
typedef struct {float yaw_rate;bool world_hold;} ChassisYawCommand; // no permission field
static uint32_t tick,masked;
static bool c_online,y_online,c_enable,c_auto_spin,y_world_hold;
static float requested_rate=0.5f,tx;
static int enable_frames,imu_init_calls,hfdcan1,hfdcan3;
static bool last_was_zero;
enum {kChassisMotorCount=4,kChassisCanDataLength=8,kChassisWheelCommandId=512,
  kChassisDmFeedbackTimeoutMs=100,kChassisDmEnableRetryPeriodMs=100,
  kChassisYawSetVelocityMode=0,kChassisControlPeriodMs=2,kChassisYawEncoderMaxGapMs=300U};
static const float kChassisYawDirectionSign=-1,kChassisYawMaxRadps=9,kChassisYawMaxAccelRadps2=40,
  kChassisFoldReferenceYawRad=2.589119f,kChassisYawEncoderZeroAngleRad=0.0f,
  kChassisYawEncoderDirectionSign=1.0f,kChassisYawEncoderReductionRatio=1.0f,
  kChassisYawEncoderRangeToleranceRad=1e-3f;
#define osKernelGetTickCount() tick
#define __get_PRIMASK() masked
#define __disable_irq() (masked=1U)
#define __enable_irq() (masked=0U)
#define ChassisImuUpdate() ((void)0)
static void FdcanTransmit(int *bus,uint8_t *b,uint32_t len,uint32_t id){
  if(bus!=&hfdcan1)return;
  assert(len==8 && id==0x203U);
  static const uint8_t enable[8]={255,255,255,255,255,255,255,252};
  if(memcmp(b,enable,8)==0){assert(last_was_zero);++enable_frames;last_was_zero=false;}
  else {assert(b[4]==0 && b[5]==0 && b[6]==0 && b[7]==0);
    memcpy(&tx,b,4);last_was_zero=tx==0;}
}
static const float kChassisMaxVxMps=5,kChassisMaxVyMps=5,kChassisMaxOmegaRadps=10,
  kChassisAutoSpinOmegaRadps=6,kChassisRadiusM=0.15f,kChassisWheelRadiusM=0.01f,
  kChassisNoRefereeCurrentScale=0.5f;
static float wheel_targets[4];
#define ChassisClearIntegralAtStop(target) ((void)(target))
#define ChassisRampWheelOmega(target) memcpy(wheel_targets,target,sizeof(wheel_targets))
#define DjiMotorCurrentCalculate(motor) ((void)(motor))
#define ChassisPackWheelCurrents(data) ((void)(data))
static bool ChassisLinkGetCommand(ChassisCommand *c){*c=(ChassisCommand){.enable=c_enable,.auto_spin=c_auto_spin};return c_online;}
static bool ChassisLinkGetYawCommand(ChassisYawCommand *y){y->yaw_rate=requested_rate;y->world_hold=y_world_hold;return y_online;}
static void ChassisInitMotors(void){
  DmMotorInit(&g_chassis_app.yaw,kDmMotorTypeJ4310,kDmMotorModeVelocity,3,0x13);
  YawEncoderConfig cfg={.position_max=g_chassis_app.yaw.limits.position_max,
    .zero_angle=kChassisYawEncoderZeroAngleRad,.direction=kChassisYawEncoderDirectionSign,
    .reduction_ratio=kChassisYawEncoderReductionRatio,.max_gap_ms=kChassisYawEncoderMaxGapMs};
  YawEncoderInit(&g_chassis_app.yaw_encoder,&cfg);
}
#define FdcanInit(bus,callback) ((void)(bus))
#define ChassisLinkInit() ((void)0)
#define ChassisYawSetVelocityMode() ((void)0)
#define osDelay(ms) ((void)(ms))
static void ChassisInitImu(void){assert(enable_frames==1);++imu_init_calls;}
static void ChassisYawTransmit(void);
#include "chassis_functions.h"

static void TestGImuThroughRealWheelControl(void) {
  const float pi=3.14159265358979323846f;
  const float headings[]={-pi,-pi/2,0,pi/2,pi};
  const float vectors[][2]={{1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{0.2f,-0.3f}};
  unsigned cases=0;
  for(unsigned g=0;g<5;g++)for(unsigned c=0;c<5;c++)for(unsigned v=0;v<8;v++){
    float x=vectors[v][0],y=vectors[v][1],length=hypotf(x,y);
    if(length>1){x/=length;y/=length;}
    GimbalTranslation translation=GimbalTranslationFromImu(vectors[v][0],vectors[v][1],headings[g],true);
    ChassisCommand command={.vx=translation.vx,.vy=translation.vy,.field_relative=translation.field_relative};
    g_chassis_app.imu_ready=true;g_chassis_app.yaw_angle=headings[c];
    ChassisControl(&command); // actual C projection and actual four-wheel inverse kinematics
    float actual_x=(-wheel_targets[0]-wheel_targets[1]+wheel_targets[2]+wheel_targets[3])*
        kChassisWheelRadiusM/(4*0.707f);
    float actual_y=(wheel_targets[0]-wheel_targets[1]-wheel_targets[2]+wheel_targets[3])*
        kChassisWheelRadiusM/(4*0.707f);
    float relative=headings[g]-headings[c];
    assert(fabsf(actual_x-kChassisMaxVxMps*(cosf(relative)*x-sinf(relative)*y))<0.0001f);
    assert(fabsf(actual_y-kChassisMaxVyMps*(sinf(relative)*x+cosf(relative)*y))<0.0001f);
    cases++;
  }
  // Invalid/unready G heading preserves the already fixed body-relative path.
  for(int ready=0;ready<2;ready++){
    GimbalTranslation translation=GimbalTranslationFromImu(0.5f,0,pi/2,false);
    ChassisCommand command={.vx=translation.vx,.vy=translation.vy,.field_relative=translation.field_relative};
    g_chassis_app.imu_ready=ready;g_chassis_app.yaw_angle=pi/2;ChassisControl(&command);
    assert(fabsf(wheel_targets[0]+176.75f)<0.001f && wheel_targets[1]<0 && wheel_targets[2]>0);
  }
  printf("PASS: %u G-IMU-to-real-C-wheel direction cases, including simultaneous heading changes\n",cases);
}

static void TestYawEncoderThroughRealWheelControl(void) {
  const double pi=3.14159265358979323846;
  YawEncoderConfig cfg={.position_max=12.5f,.zero_angle=kChassisYawEncoderZeroAngleRad,
    .direction=kChassisYawEncoderDirectionSign,.reduction_ratio=kChassisYawEncoderReductionRatio,
    .max_gap_ms=kChassisYawEncoderMaxGapMs};
  YawEncoderInit(&g_chassis_app.yaw_encoder,&cfg);
  g_chassis_app.yaw_fault_latched=false;
  // Even with C IMU offline / drifting wildly, gimbal_relative uses unwrapped encoder directly.
  g_chassis_app.imu_ready=false;
  g_chassis_app.yaw_angle=2.1f;
  // Walk physical CCW turret relative angle across multiple 25-rad protocol boundaries (0 .. 80 rad).
  unsigned cases=0;
  for(int step=0;step<=800;step++) {
    double rel_angle=0.1*(double)step;
    double motor_angle=(double)kChassisYawEncoderDirectionSign*rel_angle;
    double wrapped=remainder(motor_angle,25.0);
    if(wrapped>12.5) wrapped-=25.0;
    if(wrapped<-12.5) wrapped+=25.0;
    tick+=2U;
    assert(YawEncoderUpdate(&g_chassis_app.yaw_encoder,(float)wrapped,1U,tick));
    if(step%25==0) {
      ChassisCommand cmd={.vx=0.5f,.vy=-0.25f,.gimbal_relative=true};
      ChassisControl(&cmd);
      float actual_x=(-wheel_targets[0]-wheel_targets[1]+wheel_targets[2]+wheel_targets[3])*
          kChassisWheelRadiusM/(4.0f*0.707f);
      float actual_y=(wheel_targets[0]-wheel_targets[1]-wheel_targets[2]+wheel_targets[3])*
          kChassisWheelRadiusM/(4.0f*0.707f);
      double expected_rel=remainder(rel_angle,2.0*pi);
      float exp_vx=kChassisMaxVxMps*(float)(cos(expected_rel)*0.5 - sin(expected_rel)*(-0.25));
      float exp_vy=kChassisMaxVyMps*(float)(sin(expected_rel)*0.5 + cos(expected_rel)*(-0.25));
      assert(fabsf(actual_x-exp_vx)<0.001f && fabsf(actual_y-exp_vy)<0.001f);
      cases++;
    }
  }
  // Timeout or fault latch safely falls back to chassis-body passthrough.
  tick+=200U;
  ChassisCommand cmd={.vx=0.4f,.vy=0.2f,.gimbal_relative=true};
  ChassisControl(&cmd);
  float fb_x=(-wheel_targets[0]-wheel_targets[1]+wheel_targets[2]+wheel_targets[3])*
      kChassisWheelRadiusM/(4.0f*0.707f);
  float fb_y=(wheel_targets[0]-wheel_targets[1]-wheel_targets[2]+wheel_targets[3])*
      kChassisWheelRadiusM/(4.0f*0.707f);
  assert(fabsf(fb_x-2.0f)<0.001f && fabsf(fb_y-1.0f)<0.001f);

  // 小陀螺联合：auto_spin 叠加底盘自转，同时关节角连续反向跨多个 25 rad
  // 协议周期，平移分量仍按展开后的相对角旋转，不出现 7.6° 跳变。
  YawEncoderInit(&g_chassis_app.yaw_encoder,&cfg);
  g_chassis_app.imu_ready=true;
  unsigned spin_cases=0;
  for(int step=0;step<=1600;step++) {
    double rel_angle=-0.05*(double)step; // 0 .. -80 rad continuous turret rotation
    double motor_angle=(double)kChassisYawEncoderDirectionSign*rel_angle;
    double wrapped=remainder(motor_angle,25.0);
    if(wrapped>12.5) wrapped-=25.0;
    if(wrapped<-12.5) wrapped+=25.0;
    tick+=2U;
    assert(YawEncoderUpdate(&g_chassis_app.yaw_encoder,(float)wrapped,1U,tick));
    if(step%100==0) {
      ChassisCommand spin={.vx=0.4f,.vy=-0.3f,.gimbal_relative=true,.auto_spin=true};
      ChassisControl(&spin);
      float sx=(-wheel_targets[0]-wheel_targets[1]+wheel_targets[2]+wheel_targets[3])*
          kChassisWheelRadiusM/(4.0f*0.707f);
      float sy=(wheel_targets[0]-wheel_targets[1]-wheel_targets[2]+wheel_targets[3])*
          kChassisWheelRadiusM/(4.0f*0.707f);
      double expected_rel=remainder(rel_angle,2.0*pi);
      float exp_vx=kChassisMaxVxMps*(float)(cos(expected_rel)*0.4 - sin(expected_rel)*(-0.3));
      float exp_vy=kChassisMaxVyMps*(float)(sin(expected_rel)*0.4 + cos(expected_rel)*(-0.3));
      assert(fabsf(sx-exp_vx)<0.001f && fabsf(sy-exp_vy)<0.001f);
      // Common rotation term is still present (auto_spin adds constant rad/s).
      float rot=(wheel_targets[0]+wheel_targets[1]+wheel_targets[2]+wheel_targets[3])*
          kChassisWheelRadiusM/(4.0f*kChassisRadiusM);
      assert(fabsf(rot-kChassisAutoSpinOmegaRadps)<0.001f);
      spin_cases++;
    }
  }
  printf("PASS: %u DM4310 encoder-based gimbal-relative wheel cases (across 25-rad wraps), spin+wrap cases %u and fallback\n",cases,spin_cases);
}

static void TestAutoSpinYawCompensation(void) {
  tick=30000U;c_online=true;c_enable=true;y_online=true;
  g_chassis_app.imu_ready=true;
  g_chassis_app.yaw_last_rx_tick=tick;
  g_chassis_app.yaw.state.error_code=1U;
  g_chassis_app.yaw_fault_latched=false;
  g_chassis_app.yaw_reenable_tick=tick;

  // Normal mode: operator zero still stops immediately even if chassis gyro is nonzero.
  c_auto_spin=false;requested_rate=0.0f;g_chassis_app.yaw_rate=4.0f;
  g_chassis_app.yaw.state.given_omega=0.0f;
  ChassisTaskLoop();assert(tx==0.0f);

  // v4 world_hold without auto_spin: zero operator rate cancels chassis rotation.
  c_auto_spin=false;y_world_hold=true;requested_rate=0.0f;g_chassis_app.yaw_rate=4.0f;
  g_chassis_app.yaw.state.given_omega=0.0f;
  for(int i=0;i<100;i++)ChassisTaskLoop();
  assert(fabsf(tx-4.0f)<1e-4f);
  y_world_hold=false;

  // Small-spin mode: zero operator rate cancels measured +6 rad/s chassis spin.
  c_auto_spin=true;requested_rate=0.0f;g_chassis_app.yaw_rate=6.0f;
  g_chassis_app.yaw.state.given_omega=0.0f;
  for(int i=0;i<100;i++)ChassisTaskLoop();
  assert(fabsf(tx-6.0f)<1e-4f);

  // Yaw trim is a world-rate addition: rate=+1 -> joint = 1-6 = -5 -> motor +5.
  requested_rate=1.0f;g_chassis_app.yaw.state.given_omega=0.0f;
  for(int i=0;i<100;i++)ChassisTaskLoop();
  assert(fabsf(tx-5.0f)<1e-4f);

  // Opposite chassis spin sign: measured -6 -> motor -6.
  requested_rate=0.0f;g_chassis_app.yaw_rate=-6.0f;
  g_chassis_app.yaw.state.given_omega=0.0f;
  for(int i=0;i<100;i++)ChassisTaskLoop();
  assert(fabsf(tx+6.0f)<1e-4f);

  // Joint command clamps to 9 rad/s: rate=-3, chassis=+6 -> world-base=-9 -> +9.
  requested_rate=-3.0f;g_chassis_app.yaw_rate=6.0f;
  g_chassis_app.yaw.state.given_omega=0.0f;
  for(int i=0;i<300;i++)ChassisTaskLoop();
  assert(fabsf(tx-9.0f)<1e-4f);

  // Motor fault in spin mode falls back to immediate zero.
  c_auto_spin=true;requested_rate=0.0f;g_chassis_app.yaw_rate=6.0f;
  g_chassis_app.yaw_fault_latched=true;
  g_chassis_app.yaw.state.given_omega=3.0f;
  ChassisTaskLoop();assert(tx==0.0f);
  g_chassis_app.yaw_fault_latched=false;
  c_auto_spin=false;y_world_hold=false;requested_rate=0.0f;g_chassis_app.yaw_rate=0.0f;
  puts("PASS: small-spin gimbal world-heading compensation, trim addition, clamp and fault fallback");
}

static void TestBootAutoZero(void){
  const float pi=3.14159265358979323846f;
  YawEncoderConfig cfg={.position_max=g_chassis_app.yaw.limits.position_max,
    .zero_angle=0.0f,.direction=1.0f,.reduction_ratio=1.0f,.max_gap_ms=300U};
  YawEncoderInit(&g_chassis_app.yaw_encoder,&cfg);
  g_chassis_app.yaw_encoder_zeroed=false;
  const float raw=-2.978f;
  // Invalid/out-of-range first frames must not capture the zero point.
  assert(!ChassisCaptureYawEncoderZero(raw,8U));
  assert(!ChassisCaptureYawEncoderZero(NAN,1U));
  assert(!ChassisCaptureYawEncoderZero(13.0f,1U));
  assert(!g_chassis_app.yaw_encoder_zeroed);
  assert(ChassisCaptureYawEncoderZero(raw,1U));
  assert(g_chassis_app.yaw_encoder_zeroed);
  float expected_zero=raw-kChassisFoldReferenceYawRad;
  assert(fabsf(g_chassis_app.yaw_encoder.config.zero_angle-expected_zero)<1e-5f);
  // Only the first valid frame changes the zero point.
  assert(!ChassisCaptureYawEncoderZero(raw+1.0f,1U));
  assert(fabsf(g_chassis_app.yaw_encoder.config.zero_angle-expected_zero)<1e-5f);
  tick=50000U;
  assert(YawEncoderUpdate(&g_chassis_app.yaw_encoder,raw,1U,tick));
  assert(fabsf(g_chassis_app.yaw_encoder.relative_angle-kChassisFoldReferenceYawRad)<1e-4f);
  tick+=2U;
  assert(YawEncoderUpdate(&g_chassis_app.yaw_encoder,raw+0.1f,1U,tick));
  float moved=fabsf(remainderf(g_chassis_app.yaw_encoder.relative_angle-
      kChassisFoldReferenceYawRad,2.0f*pi)-0.1f);
  assert(moved<1e-4f);
  puts("PASS: boot auto-zero captures first valid DM feedback at folded reference beta_fold");
}

int main(void){
  assert(ChassisTaskInit()==2 && enable_frames==1 && imu_init_calls==1 && tx==0);
  ChassisTaskLoop();assert(enable_frames==1 && tx==0);
  tick=99;ChassisTaskLoop();assert(enable_frames==1);
  tick=100;ChassisTaskLoop();assert(enable_frames==2 && tx==0);

  tick=2000;enable_frames=0;
  g_chassis_app.yaw_last_rx_tick=tick;g_chassis_app.yaw.state.error_code=1;
  // The IMU flag does not affect any command combination. No Yaw permit exists.
  for(int n=0;n<16;n++){
    c_online=n&1;c_enable=n&2;y_online=n&4;g_chassis_app.imu_ready=n&8;
    g_chassis_app.yaw_rate=4;g_chassis_app.control_dt=NAN;
    g_chassis_app.yaw.state.given_omega=0;ChassisTaskLoop();
    assert(fabsf(tx-((n&7)==7?-0.08f:0))<1e-6f);
  }
  assert(enable_frames==0);
  c_online=c_enable=y_online=true;g_chassis_app.imu_ready=false;
  requested_rate=1;for(int i=0;i<100;i++){ChassisTaskLoop();}assert(fabsf(tx+1)<1e-6f);
  requested_rate=0;ChassisTaskLoop();assert(tx==0); // no base compensation on zero
  requested_rate=-1;for(int i=0;i<100;i++){ChassisTaskLoop();}assert(fabsf(tx-1)<1e-6f);
  requested_rate=0;ChassisTaskLoop();assert(tx==0);
  requested_rate=1;g_chassis_app.yaw_fault_latched=true;ChassisTaskLoop();assert(tx==0);
  g_chassis_app.yaw_fault_latched=false;g_chassis_app.yaw.state.error_code=10;ChassisTaskLoop();assert(tx==0);
  g_chassis_app.yaw.state.error_code=1;tick+=101;ChassisTaskLoop();assert(tx==0);
  g_chassis_app.yaw_last_rx_tick=tick;ChassisTaskLoop();assert(fabsf(tx+0.08f)<1e-6f);
  y_online=false;ChassisTaskLoop();assert(tx==0);
  y_online=true;c_enable=false;ChassisTaskLoop();assert(tx==0);

  tick+=101;g_chassis_app.yaw.state.error_code=0;
  int before=enable_frames;ChassisTaskLoop();assert(enable_frames==before+1 && tx==0);
  ChassisTaskLoop();assert(enable_frames==before+1);
  ChassisCommand drive={.vx=0.2f};
  g_chassis_app.imu_ready=true;g_chassis_app.yaw_angle=1.5707963268f;
  ChassisControl(&drive);assert(fabsf(wheel_targets[0]+70.7f)<0.001f && wheel_targets[1]<0);
  drive.field_relative=true;ChassisControl(&drive);assert(wheel_targets[0]<0 && wheel_targets[1]>0);
  g_chassis_app.imu_ready=false;ChassisControl(&drive);assert(wheel_targets[0]==0 && wheel_targets[1]==0);
  TestGImuThroughRealWheelControl();
  TestYawEncoderThroughRealWheelControl();
  TestAutoSpinYawCompensation();
  TestBootAutoZero();
  puts("PASS: power-on enable, direct joint speed without IMU/Yaw permit, immediate zero, faults/timeouts, wheel frames");
}

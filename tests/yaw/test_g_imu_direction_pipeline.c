// Real G IMU update + real G sender + real C translation/wheel equations.
// Only sensor bus, clock, remote source and current-loop peripherals are mocked.
#include "bmi088_runtime_stub.h"
#include "dev_bmi088_yaw.h"
#include "alg_gimbal_translation.h"
#include "alg_yaw_encoder.h"
#include "app_chassis_link.h"

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static Bmi088Object g_bmi088;
static Bmi088YawObject g_imu_yaw;
static struct {
  bool is_gimbal_initialized;
  struct {
    uint32_t imu_last_tick;
    float control_dt, yaw_angle, yaw_rate, yaw_command_rate;
    Bmi088Status imu_status;
    bool imu_ready;
    GimbalTranslationHeading translation_heading;
  } gimbal;
} g_standard;
static struct {
  struct { int16_t ch2, ch3, wheel; } rocker;
  struct { int w, a, s, d, q, e; } key;
} g_dt7_object;
static uint32_t tick, masked;
static bool online = true, c_ready = true, motor_online = false, yaw_fault = false;
static uint8_t yaw_error_code = 1U;
static ChassisCommand sent;
static float sent_yaw, g_yaw_pending_mouse_delta;
static bool sent_world_hold;
enum {
  kStandardChassisLinkDivider = 5, kStandardChassisPeriodMs = 2,
  kStandardPitchModeFoldingAlign = 1, kStandardPitchModeFolding = 2,
  kStandardPitchModeFolded = 3, kStandardPitchModeUnfolded = 5, kStandardImuGyroZAxis = 2,
};
static int g_standard_pitch_mode = kStandardPitchModeUnfolded;
static bool g_standard_fold_align_active, g_standard_fold_align_initialized,
    g_standard_fold_align_detected;
static uint32_t g_standard_fold_align_start_tick, g_standard_fold_align_duration_ms;
static float g_standard_fold_align_start_rel, g_standard_fold_align_delta_rel,
    g_standard_fold_align_commanded_delta, g_standard_fold_align_rel_per_wz_sign = 1.0f;
static uint32_t g_standard_fold_align_last_command_tick;
static const float kStandardFoldReferenceYawRad = 2.589119f;
static const float kStandardFoldAlignKp = 8.0f;
static const float kStandardFoldChassisMaxOmegaRadps = 7.0f;
static const float kStandardFoldChassisMaxAlphaRadps2 = 28.0f;
static const float kStandardFoldAlignDoneToleranceRad = 0.02f;
static const uint32_t kStandardFoldAlignSettleTimeoutMs = 2000U;
static const float kStandardMaxOmegaRadps = 10.0f;
static const float kStandardChassisYawWheelDeadband = 0.05f;
#include "gimbal_translation_config.h" // actual production installation sign
static const float kStandardGimbalYawWorldOffsetRad = 0.0f;
static const float kStandardGimbalYawMaxOmegaRadps = 3.0f;
static const float kStandardImuYawRateSign = 1.0f;
#define osKernelGetTickCount() tick
#define __get_PRIMASK() masked
#define __disable_irq() (masked = 1U)
#define __enable_irq() (masked = 0U)
#define StandardIsUnitTestMode() false
#define StandardIsSafeMode() false
#define StandardGimbalYawRateCommand() 1.25f
#define StandardAutoSpinIsEnabled() false
static bool Feedback(ChassisYawFeedback *feedback) {
  *feedback = (ChassisYawFeedback){
      .chassis_imu_ready = c_ready,
      .motor_feedback_online = motor_online,
      .fault_latched = yaw_fault,
      .error_code = yaw_error_code};
  return online;
}
#define ChassisLinkGetYawFeedback Feedback
void ChassisLinkSendCommand(float x, float y, float wz, bool enable,
                            bool spin, bool field, bool gimbal) {
  sent = (ChassisCommand){.vx = x, .vy = y, .wz = wz, .enable = enable,
                          .auto_spin = spin, .field_relative = field,
                          .gimbal_relative = gimbal};
}
void ChassisLinkSendYawCommand(float rate, bool world_hold) {
  sent_yaw = rate; sent_world_hold = world_hold;
}
#include "gimbal_imu_update.h"
#include "g_imu_direction_publication.h"

typedef struct { struct { float given_omega, given_current; } state; } TestWheel;
static struct {
  bool imu_ready;
  bool yaw_fault_latched;
  float yaw_angle;
  YawEncoder yaw_encoder;
  TestWheel wheel[4];
} g_chassis_app;
// Run the real C gyro integrator on a separate sensor/state, then feed its
// measured angle to the existing real wheel-control fixture below.
static Bmi088Object c_imu_sensor;
static Bmi088YawObject g_chassis_imu_yaw;
static struct {
  uint32_t imu_last_tick;
  float control_dt, yaw_angle, yaw_rate;
  Bmi088Status imu_status;
  bool imu_ready;
} c_imu_state;
#include "chassis_translation_config.h"
#define g_bmi088 c_imu_sensor
#define g_chassis_app c_imu_state
#include "chassis_imu_update.h"
#undef g_chassis_app
#undef g_bmi088
static float wheel_targets[4];
static int hfdcan3;
enum { kChassisMotorCount = 4, kChassisCanDataLength = 8,
       kChassisWheelCommandId = 0x200, kChassisDmFeedbackTimeoutMs = 100 };
static const float kChassisMaxVxMps = 5, kChassisMaxVyMps = 5;
static const float kChassisMaxOmegaRadps = 10, kChassisAutoSpinOmegaRadps = 4;
static const float kChassisRadiusM = 0.15f, kChassisWheelRadiusM = 0.01f;
static const float kChassisNoRefereeCurrentScale = 0.5f;
#define ChassisClearIntegralAtStop(target) ((void)(target))
#define ChassisRampWheelOmega(target) memcpy(wheel_targets, target, sizeof(wheel_targets))
#define DjiMotorCurrentCalculate(motor) ((void)(motor))
#define ChassisPackWheelCurrents(data) ((void)(data))
#define ChassisYawTransmit() ((void)0)
#define FdcanTransmit(bus, data, length, id) \
  ((void)(bus), (void)(data), (void)(length), (void)(id))
#include "chassis_translation_control.h"

static const float kPi = 3.14159265358979323846f;
static void Near(float actual, float expected) {
  if (!(fabsf(actual - expected) < 0.0001f)) {
    fprintf(stderr, "actual %.8f, expected %.8f\n", actual, expected);
    assert(false);
  }
}
static void Frame(void) {
  for (int i = 0; i < kStandardChassisLinkDivider; ++i) ChassisTaskLoop();
  Near(sent_yaw, 1.25f); // translation and dial must not change manual Yaw
  assert(!sent_world_hold);
  assert(sent.enable);
}
static void CheckWorldVelocity(float chassis_heading, float world_x,
                               float world_y, float expected_wz) {
  g_chassis_app.imu_ready = c_ready;
  g_chassis_app.yaw_angle = chassis_heading;
  ChassisControl(&sent);
  float vx = (-wheel_targets[0] - wheel_targets[1] + wheel_targets[2] +
               wheel_targets[3]) * kChassisWheelRadiusM / (4.0f * 0.707f);
  float vy = (wheel_targets[0] - wheel_targets[1] - wheel_targets[2] +
               wheel_targets[3]) * kChassisWheelRadiusM / (4.0f * 0.707f);
  float wz = (wheel_targets[0] + wheel_targets[1] + wheel_targets[2] +
               wheel_targets[3]) * kChassisWheelRadiusM / (4.0f * kChassisRadiusM);
  Near(cosf(chassis_heading) * vx - sinf(chassis_heading) * vy, world_x);
  Near(sinf(chassis_heading) * vx + cosf(chassis_heading) * vy, world_y);
  Near(wz, expected_wz);
}
static void StepImu(unsigned count) {
  for (unsigned i = 0; i < count; ++i) {
    tick += 2U;
    StandardGimbalImuUpdate();
  }
}
static void TestCurrentGHeadingBeforeCalibration(void) {
  Bmi088TestReset(&g_bmi088);
  Bmi088YawInit(&g_imu_yaw, tick, kStandardImuGyroZAxis, kStandardImuYawRateSign);
  g_standard.is_gimbal_initialized = true;
  g_dt7_object.rocker.ch3 = -330;
  // Calibrated hardware: G raw Z gyro is CCW-positive like C. The fixed
  // operator-axis alignment adds +90 to the translation vector, so a +90 G
  // heading sends this stick along -X.
  g_bmi088.gyro_sensitivity = (kPi / 2.0f) / 1000.0f;
  g_imu_test.gyro[0] = g_imu_test.gyro[1] = 0;
  g_imu_test.gyro[2] = 1000;
  StepImu(500);
  assert(!g_imu_yaw.ready && g_imu_yaw.rejected_windows > 0U);
  Frame();
  assert(sent.field_relative); // valid G sample, NOT calibration-ready
  Near(sent.vx, -0.5f); Near(sent.vy, 0);
  // With the SAME G orientation, turning only C cannot change world direction.
  CheckWorldVelocity(0, -2.5f, 0, 0);
  CheckWorldVelocity(kPi / 2, -2.5f, 0, 0);
  CheckWorldVelocity(-kPi / 2, -2.5f, 0, 0);
  CheckWorldVelocity(kPi, -2.5f, 0, 0);

  // Later calibration completion must not snap the moving reference back to 0.
  g_imu_test.gyro[2] = 0;
  StepImu(800);
  assert(g_imu_yaw.ready);
  Frame(); Near(sent.vx, -0.5f); Near(sent.vy, 0);
  CheckWorldVelocity(-kPi / 2, -2.5f, 0, 0);

  // Missing reads retain the same fixed-axis alignment in the body fallback.
  g_imu_test.read_ok = false; StepImu(1); Frame();
  assert(!sent.field_relative); Near(sent.vx, 0); Near(sent.vy, 0.5f);
  g_imu_test.read_ok = true; StepImu(1); Frame();
  assert(!g_imu_yaw.ready && sent.field_relative);
  Near(sent.vx, -0.5f); Near(sent.vy, 0);
  CheckWorldVelocity(kPi / 2, -2.5f, 0, 0);

  // Real negative rotation: +90 -> -90 while calibration remains pending.
  g_imu_test.gyro[2] = -1000; StepImu(1000); Frame();
  assert(!g_imu_yaw.ready && sent.field_relative);
  Near(sent.vx, 0.5f); Near(sent.vy, 0);
  CheckWorldVelocity(0, 2.5f, 0, 0);
  CheckWorldVelocity(kPi / 2, 2.5f, 0, 0);

  // G is now at 0, C at +90; retain current G reference plus fixed alignment.
  g_imu_test.gyro[2] = 1000; StepImu(500); Frame();
  Near(sent.vx, 0); Near(sent.vy, 0.5f);
  CheckWorldVelocity(kPi / 2, 0, 2.5f, 0);

  StepImu(1000); Frame(); // another +180, including heading wrap
  Near(sent.vx, 0); Near(sent.vy, -0.5f);
  CheckWorldVelocity(-kPi / 2, 0, -2.5f, 0);
  puts("PASS: raw G gyro -> aligned operator translation -> real C wheels, without changing IMU handedness or calibration behavior");
}
static void TestDialDirection(void) {
  const int16_t wheel[] = {-2000, -660, -330, -20, 0, 20, 330, 660, 2000};
  const float expected[] = {-1, -1, -0.5f, 0, 0, 0, 0.5f, 1, 1};
  g_standard.is_gimbal_initialized = true;
  for (unsigned i = 0; i < sizeof(wheel) / sizeof(wheel[0]); ++i) {
    g_dt7_object.rocker.wheel = wheel[i]; Frame();
    Near(sent.wz, expected[i]);
    CheckWorldVelocity(kPi / 2, 0, 0, expected[i] * kChassisMaxOmegaRadps);
  }
  // Only reverse the dial. The keyboard and auto-spin meanings must not change.
  g_dt7_object.rocker.wheel = 0;
  g_dt7_object.key.q = 1; Frame(); Near(sent.wz, -1);
  g_dt7_object.key.q = 0; g_dt7_object.key.e = 1; Frame(); Near(sent.wz, 1);
  g_dt7_object.rocker.wheel = 330; Frame(); Near(sent.wz, 1);
  g_dt7_object.key.e = 0; g_dt7_object.key.q = 1; Frame(); Near(sent.wz, -0.5f);
  puts("PASS: real dial input -> real sender -> wheel rotation, with Q/E unchanged");
}
static void TestOperatorAxes(void) {
  // These expected vectors explicitly encode the requested order:
  // reflect RC lateral first, then R(+90). No IMU-sign change is involved.
  static const struct { int16_t ch3, ch2; float x, y; } cases[] = {
    {-330, 0, 0, 0.5f}, {330, 0, 0, -0.5f},
    {0, 330, 0.5f, 0}, {0, -330, -0.5f, 0},
    {-660, 660, 0.70710678f, 0.70710678f},
    {-660, -660, -0.70710678f, 0.70710678f},
    {660, 660, 0.70710678f, -0.70710678f},
    {660, -660, -0.70710678f, -0.70710678f},
    {0, 0, 0, 0},
  };
  const float g_headings[] = {0, kPi / 2, -kPi / 2};
  const float c_headings[] = {0, kPi / 2, -kPi / 2, kPi};
  unsigned count = 0;
  assert(kStandardGimbalYawWorldRotationSign == 1.0f);
  g_standard.is_gimbal_initialized = true;
  g_standard.gimbal.translation_heading.available = true;
  for (unsigned g = 0; g < 3; ++g) {
    g_standard.gimbal.translation_heading.angle = g_headings[g];
    for (unsigned v = 0; v < sizeof(cases) / sizeof(cases[0]); ++v) {
      g_dt7_object.rocker.ch3 = cases[v].ch3;
      g_dt7_object.rocker.ch2 = cases[v].ch2;
      float x = cosf(g_headings[g]) * cases[v].x - sinf(g_headings[g]) * cases[v].y;
      float y = sinf(g_headings[g]) * cases[v].x + cosf(g_headings[g]) * cases[v].y;
      Frame(); assert(sent.field_relative);
      Near(sent.vx, x); Near(sent.vy, y); Near(sent.wz, 0);
      for (unsigned c = 0; c < 4; ++c) {
        CheckWorldVelocity(c_headings[c], x * 5, y * 5, 0);
        ++count;
      }
    }
  }
  // Do not separately reflect keyboard A/D. All translation still receives
  // the common +90 alignment; its existing input signs otherwise stay intact.
  g_standard.gimbal.translation_heading.angle = 0;
  g_dt7_object.rocker.ch3 = g_dt7_object.rocker.ch2 = 0;
  g_dt7_object.key.a = 1; Frame(); Near(sent.vx, -1); Near(sent.vy, 0);
  g_dt7_object.key.a = 0; g_dt7_object.key.d = 1;
  Frame(); Near(sent.vx, 1); Near(sent.vy, 0);
  g_dt7_object.key.d = 0; g_dt7_object.key.w = 1;
  Frame(); Near(sent.vx, 0); Near(sent.vy, -1);
  g_dt7_object.key.w = 0; g_dt7_object.key.s = 1;
  Frame(); Near(sent.vx, 0); Near(sent.vy, 1);
  printf("PASS: %u real-sender-to-wheel axis cases, RC lateral reflection then +90 rotation, with validated IMU/dial/Yaw signs retained\n", count);
}
static void TestRigidCorotationDiagnostics(void) {
  // These are explicit plant/sensor hypotheses, NOT readings from the robot.
  // Calibrated G and C raw gyros are both CCW-positive. With G response 1:1,
  // C normalized gain +1 cancels, zero leaves the G rotation on top of
  // physical body rotation, and -1 adds another turn.
  const int degrees[] = {-90, -60, -30, -15, 15, 30, 60, 90};
  const int c_gain[] = {1, 0, -1};
  unsigned count = 0;
  assert(kStandardGimbalYawWorldRotationSign == 1.0f);
  assert(fabsf(kChassisImuYawRateSign) == 1.0f);
  for (unsigned a = 0; a < 8; ++a) for (unsigned mode = 0; mode < 3; ++mode) {
    tick = masked = 0;
    memset(&g_standard, 0, sizeof(g_standard));
    memset(&g_chassis_app, 0, sizeof(g_chassis_app));
    memset(&c_imu_state, 0, sizeof(c_imu_state));
    memset(&g_dt7_object, 0, sizeof(g_dt7_object));
    Bmi088TestReset(&g_bmi088);
    Bmi088TestReset(&c_imu_sensor);
    g_bmi088.gyro_sensitivity = c_imu_sensor.gyro_sensitivity = kPi / 1800.0f;
    Bmi088YawInit(&g_imu_yaw, 0, kStandardImuGyroZAxis, kStandardImuYawRateSign);
    memset(&g_chassis_imu_yaw, 0, sizeof(g_chassis_imu_yaw));
    Bmi088YawInit(&g_chassis_imu_yaw, tick, kChassisImuGyroZAxis,
                  kChassisImuYawRateSign);
    g_standard.is_gimbal_initialized = true;
    g_dt7_object.rocker.ch3 = -330;
    online = c_ready = true;
    // Both boards must first pass their stationary zero-bias window.
    for (unsigned sample = 0; sample < 400; ++sample) {
      tick += 2U;
      memset(g_imu_test.gyro, 0, sizeof(g_imu_test.gyro));
      StandardGimbalImuUpdate();
      ChassisImuUpdate();
    }
    assert(g_imu_yaw.ready && c_imu_state.imu_ready);
    for (unsigned sample = 0; sample < 500; ++sample) {
      tick += 2U;
      memset(g_imu_test.gyro, 0, sizeof(g_imu_test.gyro));
      g_imu_test.gyro[kStandardImuGyroZAxis] = (int16_t)(degrees[a] * 10);
      StandardGimbalImuUpdate();
      memset(g_imu_test.gyro, 0, sizeof(g_imu_test.gyro));
      g_imu_test.gyro[kChassisImuGyroZAxis] =
          (int16_t)((float)(c_gain[mode] * degrees[a] * 10) / kChassisImuYawRateSign);
      ChassisImuUpdate();
    }
    float physical_angle = (float)degrees[a] * kPi / 180.0f;
    float g_angle = kStandardGimbalYawWorldRotationSign *
                    g_standard.gimbal.translation_heading.angle;
    Near(g_angle, physical_angle);
    Near(c_imu_state.yaw_angle, (float)c_gain[mode] * physical_angle);
    Frame(); assert(sent.field_relative && c_imu_state.imu_ready);
    g_chassis_app.imu_ready = c_imu_state.imu_ready;
    g_chassis_app.yaw_angle = c_imu_state.yaw_angle;
    ChassisControl(&sent);
    float vx = (-wheel_targets[0] - wheel_targets[1] + wheel_targets[2] +
                 wheel_targets[3]) * kChassisWheelRadiusM / (4.0f * 0.707f);
    float vy = (wheel_targets[0] - wheel_targets[1] - wheel_targets[2] +
                 wheel_targets[3]) * kChassisWheelRadiusM / (4.0f * 0.707f);
    Near(hypotf(vx, vy), 2.5f);
    // The present neutral forward command is +Y after fixed +90 alignment.
    float body_delta = atan2f(-vx, vy);
    float world_delta = physical_angle + body_delta;
    float expected = (float)(2 - c_gain[mode]) * physical_angle;
    Near(cosf(world_delta), cosf(expected));
    Near(sinf(world_delta), sinf(expected));
    if (c_gain[mode] == 1) { Near(vx, 0); Near(vy, 2.5f); }
    ++count;
  }
  printf("PASS: %u raw-G/raw-C-integrator-to-wheel diagnostic cases; C matches -> 1a world turn, C zero -> 2a, C reversed -> 3a (model hypotheses only)\n", count);
}
static void TestYawEncoderEndToEndPipeline(void) {
  tick = 1000U;
  masked = 0U;
  memset(&g_standard, 0, sizeof(g_standard));
  memset(&g_chassis_app, 0, sizeof(g_chassis_app));
  memset(&g_dt7_object, 0, sizeof(g_dt7_object));
  g_standard.is_gimbal_initialized = true;
  // Simulate severe dual-IMU drift: G thinks heading is +1.4 rad, C thinks -0.9 rad.
  g_standard.gimbal.translation_heading.available = true;
  g_standard.gimbal.translation_heading.angle = 1.4f;
  c_ready = true;
  g_chassis_app.imu_ready = true;
  g_chassis_app.yaw_angle = -0.9f;
  online = true;
  motor_online = true;
  yaw_fault = false;
  yaw_error_code = 1U;
  YawEncoderConfig cfg = {
      .position_max = 12.5f,
      .zero_angle = 0.0f,
      .direction = -1.0f,
      .reduction_ratio = 1.0f,
      .max_gap_ms = 300U,
  };
  YawEncoderInit(&g_chassis_app.yaw_encoder, &cfg);
  // Operator pushes left stick forward (ch3 = -330 -> after R(+90) alignment: +Y in gimbal frame).
  g_dt7_object.rocker.ch3 = -330;
  // Turret rotated +90 deg CCW relative to chassis, then wrapped across multiple 25-rad turns.
  const double step_rad = 0.1;
  unsigned checks = 0;
  for (int i = 0; i <= 600; ++i) {
    double rel = step_rad * (double)i;
    double raw = remainder(-rel, 25.0);
    if (raw > 12.5) raw -= 25.0;
    if (raw < -12.5) raw += 25.0;
    tick += 2U;
    assert(YawEncoderUpdate(&g_chassis_app.yaw_encoder, (float)raw, 1U, tick));
    if (i % 15 == 0) {
      Frame();
      assert(sent.gimbal_relative && !sent.field_relative);
      Near(sent.vx, 0.0f);
      Near(sent.vy, 0.5f);
      ChassisControl(&sent);
      float vx = (-wheel_targets[0] - wheel_targets[1] + wheel_targets[2] +
                  wheel_targets[3]) * kChassisWheelRadiusM / (4.0f * 0.707f);
      float vy = (wheel_targets[0] - wheel_targets[1] - wheel_targets[2] +
                  wheel_targets[3]) * kChassisWheelRadiusM / (4.0f * 0.707f);
      // Expected chassis-body direction is R(rel) * (0, +2.5) = (-2.5*sin(rel), 2.5*cos(rel)).
      Near(vx, -2.5f * (float)sin(rel));
      Near(vy, 2.5f * (float)cos(rel));
      checks++;
    }
  }
  // When encoder drops offline, G falls back cleanly to dual-IMU.
  motor_online = false;
  Frame();
  assert(!sent.gimbal_relative && sent.field_relative);
  printf("PASS: %u end-to-end G->C DM4310 encoder pipeline cases (immune to IMU drift, 25-rad wrap continuous)\n", checks);
}

int main(int argc, char **argv) {
  if (argc > 1 && strcmp(argv[1], "dial") == 0) TestDialDirection();
  else if (argc > 1 && strcmp(argv[1], "axes") == 0) TestOperatorAxes();
  else if (argc > 1 && strcmp(argv[1], "rigid") == 0) TestRigidCorotationDiagnostics();
  else if (argc > 1 && strcmp(argv[1], "encoder") == 0) TestYawEncoderEndToEndPipeline();
  else TestCurrentGHeadingBeforeCalibration();
}

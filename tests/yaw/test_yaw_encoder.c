#include "alg_yaw_encoder.h"

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

static const float kPi = 3.14159265358979323846f;
static const double kTwoPi = 6.283185307179586476925286766559;

static void Near(float actual, float expected, float tol) {
  float diff = fabsf(actual - expected);
  if (diff > kPi) {
    diff = fabsf(diff - 2.0f * kPi);
  }
  if (!(diff < tol)) {
    fprintf(stderr, "actual=%.8f expected=%.8f diff=%.8f\n", actual, expected,
            diff);
    assert(false);
  }
}

static YawEncoderConfig DefaultConfig(void) {
  return (YawEncoderConfig){
      .position_max = 12.5f,
      .zero_angle = 0.0f,
      .direction = 1.0f,
      .reduction_ratio = 1.0f,
      .max_gap_ms = 300U,
  };
}

int main(void) {
  // 1. Initial frame at tick 0 + normal positive/negative wraps (+12.4 -> -12.4 and reverse).
  YawEncoder enc;
  YawEncoderConfig cfg = DefaultConfig();
  YawEncoderInit(&enc, &cfg);
  assert(YawEncoderUpdate(&enc, 12.4f, 1U, 0U));
  assert(enc.initialized && enc.valid && enc.wraps == 0);
  Near(enc.relative_angle, (float)remainder(12.4, kTwoPi), 1e-5f);
  assert(YawEncoderIsFresh(&enc, 50U, 100U));

  assert(YawEncoderUpdate(&enc, -12.4f, 1U, 2U));
  assert(enc.wraps == 1);
  assert(fabs(enc.continuous_angle - 12.6) < 1e-5);
  Near(enc.relative_angle, (float)remainder(12.6, kTwoPi), 1e-5f);

  // Reverse cross-boundary back across +12.5 -> -12.5.
  assert(YawEncoderUpdate(&enc, 12.4f, 1U, 4U));
  assert(enc.wraps == 0);
  assert(fabs(enc.continuous_angle - 12.4) < 1e-5);
  Near(enc.relative_angle, (float)remainder(12.4, kTwoPi), 1e-5f);

  // Negative direction crossing -12.4 -> +12.4.
  YawEncoderInit(&enc, &cfg);
  assert(YawEncoderUpdate(&enc, -12.4f, 0U, 10U));
  assert(YawEncoderUpdate(&enc, 12.4f, 0U, 12U));
  assert(enc.wraps == -1);
  assert(fabs(enc.continuous_angle + 12.6) < 1e-5);
  Near(enc.relative_angle, (float)remainder(-12.6, kTwoPi), 1e-5f);

  // 2. Consecutive multi-wraps: verify 25/50/75/100 rad keep exact 25 - 4*2pi residual (-0.132741 rad/wrap).
  YawEncoderInit(&enc, &cfg);
  uint32_t tick = 100U;
  double exact_angle = 0.0;
  for (int step = 0; step <= 1000; ++step) {
    exact_angle = 0.1 * (double)step;  // 0 .. 100.0 rad
    double wrapped = remainder(exact_angle, 25.0);
    if (wrapped > 12.5) wrapped -= 25.0;
    if (wrapped < -12.5) wrapped += 25.0;
    assert(YawEncoderUpdate(&enc, (float)wrapped, 1U, tick));
    tick += 2U;
    if (step == 250 || step == 500 || step == 750 || step == 1000) {
      assert(fabs(enc.continuous_angle - exact_angle) < 1e-3);
      Near(enc.relative_angle, (float)remainder(exact_angle, kTwoPi), 1e-3f);
    }
  }
  assert(enc.wraps == 4);

  // 3. Zero offset, direction = -1, reduction_ratio != 1.
  cfg.zero_angle = 1.0f;
  cfg.direction = -1.0f;
  cfg.reduction_ratio = 2.0f;
  YawEncoderInit(&enc, &cfg);
  assert(YawEncoderUpdate(&enc, 1.0f, 1U, 10U));
  Near(enc.relative_angle, 0.0f, 1e-6f);
  assert(YawEncoderUpdate(&enc, 1.0f + 1.0f, 1U, 12U));
  Near(enc.relative_angle, -0.5f, 1e-6f);

  // 4. Fault codes (>= 8 and 2..7) & non-finite/out-of-range rejected without corrupting wraps.
  cfg = DefaultConfig();
  YawEncoderInit(&enc, &cfg);
  assert(YawEncoderUpdate(&enc, 12.4f, 1U, 100U));
  assert(YawEncoderUpdate(&enc, -12.4f, 1U, 102U));
  assert(enc.wraps == 1 && fabs(enc.continuous_angle - 12.6) < 1e-5);
  assert(!YawEncoderUpdate(&enc, 0.0f, 8U, 104U));
  assert(!enc.valid && enc.wraps == 1 && enc.previous_raw == -12.4f);
  assert(!YawEncoderUpdate(&enc, 0.0f, 2U, 106U));
  assert(!YawEncoderUpdate(&enc, NAN, 1U, 108U));
  assert(!YawEncoderUpdate(&enc, INFINITY, 1U, 110U));
  assert(!YawEncoderUpdate(&enc, 13.0f, 1U, 112U));
  assert(!YawEncoderUpdate(&enc, -13.0f, 1U, 114U));
  assert(enc.reject_count == 6U && enc.wraps == 1);
  assert(!YawEncoderIsFresh(&enc, 114U, 100U));
  assert(YawEncoderUpdate(&enc, -12.3f, 1U, 116U));
  assert(enc.valid && enc.wraps == 1 && fabs(enc.continuous_angle - 12.7) < 1e-5);

  // 5. Long-gap reset + uint32_t tick wraparound + freshness timeout.
  assert(YawEncoderUpdate(&enc, -12.3f, 1U, 0xFFFFFFF0U));
  assert(YawEncoderIsFresh(&enc, 0x00000010U, 100U));
  assert(!YawEncoderIsFresh(&enc, 0x00000080U, 100U));
  assert(YawEncoderUpdate(&enc, 1.5f, 1U, 0xFFFFFFF0U + 400U));
  assert(enc.gap_reset_count >= 1U && enc.wraps == 0 &&
         fabs(enc.continuous_angle - 1.5) < 1e-5);

  // 6. High turn-count precision (500 wraps = 12,500 rad in double).
  cfg.max_gap_ms = 0U;
  YawEncoderInit(&enc, &cfg);
  double accum = 0.0;
  for (int w = 0; w < 500; ++w) {
    assert(YawEncoderUpdate(&enc, 0.0f, 1U, (uint32_t)(w * 6 + 1)));
    assert(YawEncoderUpdate(&enc, 10.0f, 1U, (uint32_t)(w * 6 + 3)));
    assert(YawEncoderUpdate(&enc, -10.0f, 1U, (uint32_t)(w * 6 + 5)));
    accum += 25.0;
  }
  assert(enc.wraps == 500);
  Near(enc.relative_angle, (float)remainder(accum - 10.0, kTwoPi), 1e-4f);

  // 7. Invalid configs fail cleanly.
  cfg = DefaultConfig();
  cfg.direction = 0.0f;
  YawEncoderInit(&enc, &cfg);
  assert(!YawEncoderUpdate(&enc, 0.0f, 1U, 1U));
  cfg = DefaultConfig();
  cfg.reduction_ratio = 0.0f;
  YawEncoderInit(&enc, &cfg);
  assert(!YawEncoderUpdate(&enc, 0.0f, 1U, 1U));
  YawEncoderReset(&enc);
  assert(!enc.initialized && !enc.valid && enc.config.position_max == 12.5f);

  puts("PASS: DM4310 25-rad multi-turn encoder unwrapping, fault isolation, long-gap reset, and 500-wrap precision");
  return 0;
}

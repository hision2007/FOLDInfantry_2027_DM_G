#include "alg_gimbal_translation.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static const float kPi = 3.14159265358979323846f;
static void Near(float actual, float expected) {
  assert(fabsf(actual - expected) < 2e-6f);
}

int main(void) {
  // Translation starts on the first readable G sample; no calibration flag is
  // accepted by this API. Missing/non-finite samples hold, never reset, the angle.
  GimbalTranslationHeading heading = {0};
  GimbalTranslationTrackImu(&heading, kPi / 2, 1.0f, true);
  assert(heading.available); Near(heading.angle, kPi / 2);
  GimbalTranslationTrackImu(&heading, 0, 0.002f, false);
  assert(!heading.available); Near(heading.angle, kPi / 2);
  GimbalTranslationTrackImu(&heading, NAN, 0.002f, true);
  assert(!heading.available); Near(heading.angle, kPi / 2);
  GimbalTranslationTrackImu(&heading, 1, NAN, true);
  assert(!heading.available); Near(heading.angle, kPi / 2);
  GimbalTranslationTrackImu(&heading, 1, 0, true);
  assert(!heading.available); Near(heading.angle, kPi / 2);
  GimbalTranslationTrackImu(&heading, kPi, 1.0f, true);
  assert(heading.available); Near(heading.angle, -kPi / 2);
  GimbalTranslationTrackImu(NULL, 0, 0.002f, true);

  GimbalTranslation command = GimbalTranslationFromImu(0.5f, 0, 0, true);
  Near(command.vx, 0.5f);Near(command.vy, 0);assert(command.field_relative && !command.gimbal_relative);
  command = GimbalTranslationFromImu(0.5f, 0, kPi / 2, true);
  Near(command.vx, 0);Near(command.vy, 0.5f);
  command = GimbalTranslationFromImu(0.5f, 0, -kPi / 2, true);
  Near(command.vx, 0);Near(command.vy, -0.5f);
  command = GimbalTranslationFromImu(0.5f, 0, kPi, true);
  Near(command.vx, -0.5f);Near(command.vy, 0);
  command = GimbalTranslationFromImu(0, 0.5f, kPi / 2, true);
  Near(command.vx, -0.5f);Near(command.vy, 0);

  // The reference is the current angle on every call, never a boot-locked yaw.
  for (int degree = -180; degree <= 180; degree++) {
    float angle = (float)degree * kPi / 180.0f;
    command = GimbalTranslationFromImu(0.5f, 0, angle, true);
    Near(command.vx, 0.5f * cosf(angle));
    Near(command.vy, 0.5f * sinf(angle));
    Near(hypotf(command.vx, command.vy), 0.5f);
  }
  // Preserve the previous healthy projection exactly; do not rotate twice.
  unsigned comparisons = 0;
  for (int degree = -180; degree <= 180; degree += 5) {
    float angle = (float)degree * kPi / 180.0f;
    for (int ix = -2; ix <= 2; ix++) {
      for (int iy = -2; iy <= 2; iy++) {
        float x = (float)ix * 0.5f, y = (float)iy * 0.5f;
        float expected_x = cosf(angle) * x - sinf(angle) * y;
        float expected_y = sinf(angle) * x + cosf(angle) * y;
        float length = hypotf(expected_x, expected_y);
        if (length > 1) {expected_x /= length;expected_y /= length;}
        command = GimbalTranslationFromImu(x, y, angle, true);
        Near(command.vx, expected_x);Near(command.vy, expected_y);
        assert(command.field_relative && hypotf(command.vx, command.vy) <= 1.000001f);
        comparisons++;
      }
    }
  }
  // Unavailable/non-finite heading never becomes a movement interlock.
  for (int i = 0; i < 4; i++) {
    float angles[] = {0, kPi / 2, NAN, INFINITY};
    command = GimbalTranslationFromImu(0.5f, -0.25f, angles[i], false);
    assert(!command.field_relative);Near(command.vx, 0.5f);Near(command.vy, -0.25f);
  }
  command = GimbalTranslationFromImu(0.5f, -0.25f, NAN, true);
  assert(!command.field_relative);Near(command.vx, 0.5f);Near(command.vy, -0.25f);
  command = GimbalTranslationFromImu(NAN, 0.5f, 0, true);
  Near(command.vx, 0);Near(command.vy, 0.5f);
  command = GimbalTranslationFromImu(2, -2, 0, false);
  Near(command.vx, sqrtf(0.5f));Near(command.vy, -sqrtf(0.5f));
  assert(!command.field_relative && !command.gimbal_relative);

  // Encoder-primary selection sends gimbal-frame vector without G-IMU rotation.
  command = GimbalTranslationSelect(0.5f, -0.25f, true, kPi / 2, true);
  assert(command.gimbal_relative && !command.field_relative);
  Near(command.vx, 0.5f);Near(command.vy, -0.25f);
  command = GimbalTranslationSelect(0.5f, 0.0f, true, NAN, false);
  assert(command.gimbal_relative && !command.field_relative);
  Near(command.vx, 0.5f);Near(command.vy, 0.0f);
  command = GimbalTranslationSelect(2.0f, -2.0f, true, 1.23f, true);
  assert(command.gimbal_relative && !command.field_relative);
  Near(command.vx, sqrtf(0.5f));Near(command.vy, -sqrtf(0.5f));
  // Encoder unavailable falls back cleanly to dual-IMU or body-relative.
  command = GimbalTranslationSelect(0.5f, 0.0f, false, kPi / 2, true);
  assert(!command.gimbal_relative && command.field_relative);
  Near(command.vx, 0.0f);Near(command.vy, 0.5f);
  command = GimbalTranslationSelect(0.5f, -0.25f, false, kPi / 2, false);
  assert(!command.gimbal_relative && !command.field_relative);
  Near(command.vx, 0.5f);Near(command.vy, -0.25f);
  printf("PASS: current G-IMU heading, encoder-primary selection, %u old-path equivalence cases, bounded translation and nonblocking fallback\n", comparisons);
}

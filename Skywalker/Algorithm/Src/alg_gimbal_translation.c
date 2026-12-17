#include "alg_gimbal_translation.h"

#include <math.h>
#include <stddef.h>

void GimbalTranslationTrackImu(GimbalTranslationHeading *heading,
                               float yaw_rate, float dt,
                               bool sample_available) {
  if (heading == NULL) return;
  heading->available = sample_available && isfinite(yaw_rate) &&
                       isfinite(dt) && dt > 0.0f && isfinite(heading->angle);
  if (heading->available) {
    heading->angle = remainderf(heading->angle + yaw_rate * dt,
                                6.28318530717958647692f);
  }
}

static float NormalizedInput(float value) {
  return isfinite(value) ? fminf(fmaxf(value, -1.0f), 1.0f) : 0.0f;
}

GimbalTranslation GimbalTranslationFromImu(float vx, float vy,
                                           float gimbal_heading,
                                           bool heading_available) {
  GimbalTranslation command = {
      .vx = NormalizedInput(vx),
      .vy = NormalizedInput(vy),
      .field_relative = heading_available && isfinite(gimbal_heading),
      .gimbal_relative = false,
  };
  if (command.field_relative) {
    float cosine = cosf(gimbal_heading);
    float sine = sinf(gimbal_heading);
    float forward = command.vx;
    float left = command.vy;
    command.vx = cosine * forward - sine * left;
    command.vy = sine * forward + cosine * left;
  }
  float magnitude = sqrtf(command.vx * command.vx + command.vy * command.vy);
  if (magnitude > 1.0f) {
    command.vx /= magnitude;
    command.vy /= magnitude;
  }
  return command;
}

GimbalTranslation GimbalTranslationSelect(float vx, float vy,
                                          bool encoder_available,
                                          float gimbal_heading,
                                          bool imu_heading_available) {
  if (!encoder_available) {
    return GimbalTranslationFromImu(vx, vy, gimbal_heading,
                                    imu_heading_available);
  }
  GimbalTranslation command = {
      .vx = NormalizedInput(vx),
      .vy = NormalizedInput(vy),
      .field_relative = false,
      .gimbal_relative = true,
  };
  float magnitude = sqrtf(command.vx * command.vx + command.vy * command.vy);
  if (magnitude > 1.0f) {
    command.vx /= magnitude;
    command.vy /= magnitude;
  }
  return command;
}

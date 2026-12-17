#ifndef ALG_GIMBAL_TRANSLATION_H
#define ALG_GIMBAL_TRANSLATION_H

#include <stdbool.h>

// Translation heading is independent of the legacy stationary-calibration
// ready flag. The G task owns this state; no motor/enable state is stored here.
typedef struct {
  float angle;
  bool available;
} GimbalTranslationHeading;

// Consume the current G-IMU yaw-rate sample. Calibration completion/rejection
// never resets this angle. An unavailable sample holds the angle, not the stick.
void GimbalTranslationTrackImu(GimbalTranslationHeading *heading,
                               float yaw_rate, float dt,
                               bool sample_available);

// Projection only. No Yaw/wz/enable state or sensor access.
typedef struct {
  float vx;
  float vy;
  bool field_relative;
  bool gimbal_relative;
} GimbalTranslation;

// Operator +vx means the CURRENT G-board forward; +vy means its left.
// With a valid shared heading, rotate G -> field; the existing C controller
// rotates field -> chassis body. Otherwise retain usable body-relative input.
// Inputs and the output vector are bounded to the normalized command range.
GimbalTranslation GimbalTranslationFromImu(float vx, float vy,
                                           float gimbal_heading,
                                           bool heading_available);

// Select coordinate mode for G -> C translation command:
// - When C's DM4310 Yaw encoder feedback is available, send bounded gimbal-frame
//   (vx, vy) with gimbal_relative=true and no G-IMU rotation.
// - Otherwise fall back to GimbalTranslationFromImu (dual-IMU or body-relative).
GimbalTranslation GimbalTranslationSelect(float vx, float vy,
                                          bool encoder_available,
                                          float gimbal_heading,
                                          bool imu_heading_available);

#endif

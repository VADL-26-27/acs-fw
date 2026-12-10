#ifndef SERVO_H_
#define SERVO_H_

#include <stdbool.h>
#include <stdint.h>

#include "sts3215_transport.h"

typedef struct {
  uint8_t id;
  float min_angle;   // Lower command limit in degrees.
  float max_angle;   // Upper command limit in degrees.
  float zero_offset; // Shaft angle in degrees at command zero.
  bool inverted;     // Positive commands decrease the shaft angle when true.
} Servo;

// Check the ID and that the calibrated limits fit within one revolution.
int servo_init(Servo *servo);

// Call board_usart_init() before sending commands. STS3215_OK means queued.
// Write failures, including STS3215_TRANSPORT_ERR_TX_FULL, are returned to the caller.
int servo_enable(Servo *servo);
int servo_disable(Servo *servo);

// Use the servo's factory position mode and speed units.
// Position limits are inclusive and applied before calibration.
int servo_set_position(Servo *servo, float angle_deg);

// Set a positive travel speed in degrees per second for position moves.
int servo_set_velocity(Servo *servo, float deg_per_sec);

#endif // SERVO_H_

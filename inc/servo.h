#ifndef SERVO_H_
#define SERVO_H_

#include <stdbool.h>
#include <stdint.h>

#include "sts3215_transport.h"

// Gearbox between the motor shaft and the output (fin) shaft.
// motor shaft -> bevel gear (26T) -> bevel pinion (12T) -> spur input (16T) -> spur output (100T)
#define SERVO_BEVEL_PINION_TEETH 12.0f
#define SERVO_BEVEL_GEAR_TEETH   26.0f
#define SERVO_SPUR_INPUT_TEETH   16.0f
#define SERVO_SPUR_OUTPUT_TEETH  100.0f

#define TUNING_FACTOR 0.85

// Motor degrees per output degree (~2.8846).
#define SERVO_GEAR_RATIO                                                   \
  ((SERVO_BEVEL_PINION_TEETH * SERVO_SPUR_OUTPUT_TEETH) /                  \
   (SERVO_BEVEL_GEAR_TEETH * SERVO_SPUR_INPUT_TEETH)) * TUNING_FACTOR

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

// Move the geared output shaft to angle_deg (output degrees, 0 = command zero).
// Converted to a motor-side command and checked against min_angle/max_angle,
// which stay in motor-side degrees.
int servo_set_output_angle(Servo *servo, float angle_deg);

#endif // SERVO_H_

#include "servo.h"

#include <stddef.h>

#define SERVO_TURN_DEG (STS3215_STEPS_PER_REV * STS3215_DEG_PER_STEP_F)

static float shaft_angle(const Servo *servo, float angle_deg) {
  return servo->zero_offset + (servo->inverted ? -angle_deg : angle_deg);
}

static bool shaft_angle_is_valid(float angle_deg) {
  return angle_deg >= 0.0f && angle_deg <= SERVO_TURN_DEG;
}

static int validate_servo_config(const Servo *servo) {
  if (servo == NULL)
    return STS3215_ERR_NULL_PTR;
  if (servo->id > STS3215_ID_MAX || servo->min_angle > servo->max_angle ||
      !shaft_angle_is_valid(shaft_angle(servo, servo->min_angle)) ||
      !shaft_angle_is_valid(shaft_angle(servo, servo->max_angle)))
    return STS3215_ERR_INVALID_PARAM;

  return STS3215_OK;
}

static int write_u16(uint8_t id, uint8_t reg, uint16_t value) {
  const uint8_t data[] = { (uint8_t)value, (uint8_t)(value >> 8) };
  return sts3215_transport_write(id, reg, data, sizeof(data));
}

int servo_init(Servo *servo) {
  return validate_servo_config(servo);
}

int servo_enable(Servo *servo) {
  int status = validate_servo_config(servo);
  if (status != STS3215_OK)
    return status;

  const uint8_t torque = STS3215_TORQUE_ON;
  return sts3215_transport_write(servo->id, STS3215_REG_TORQUE_SWITCH, &torque,
                                 sizeof(torque));
}

int servo_disable(Servo *servo) {
  if (servo == NULL)
    return STS3215_ERR_NULL_PTR;

  const uint8_t torque = STS3215_TORQUE_OFF;
  return sts3215_transport_write(servo->id, STS3215_REG_TORQUE_SWITCH, &torque,
                                 sizeof(torque));
}

int servo_set_position(Servo *servo, float angle_deg) {
  int status = validate_servo_config(servo);
  if (status != STS3215_OK)
    return status;
  if (!(angle_deg >= servo->min_angle && angle_deg <= servo->max_angle))
    return STS3215_ERR_INVALID_PARAM;

  uint16_t steps = (uint16_t)STS3215_DegToSteps(shaft_angle(servo, angle_deg));
  if (steps == STS3215_STEPS_PER_REV)
    steps = STS3215_STEPS_PER_REV - 1U;

  return write_u16(servo->id, STS3215_REG_TARGET_POS, steps);
}

int servo_set_velocity(Servo *servo, float deg_per_sec) {
  if (servo == NULL)
    return STS3215_ERR_NULL_PTR;
  if (!(deg_per_sec > 0.0f &&
        deg_per_sec <= INT16_MAX * STS3215_DEG_PER_STEP_F))
    return STS3215_ERR_INVALID_PARAM;

  uint16_t steps_per_sec = (uint16_t)STS3215_DegToSteps(deg_per_sec);
  // A raw speed of zero selects maximum speed with the factory settings.
  if (steps_per_sec == 0U)
    steps_per_sec = 1U;

  return write_u16(servo->id, STS3215_REG_RUNNING_SPEED, steps_per_sec);
}

int servo_set_output_angle(Servo *servo, float angle_deg) {
  return servo_set_position(servo, angle_deg * SERVO_GEAR_RATIO);
}

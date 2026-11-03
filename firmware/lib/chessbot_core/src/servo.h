// The gripper servo of docs/SPEC.md sections 4.2, 5.1 and 10.2 as plain arithmetic with no hardware access: which GRIP
// angles are allowed, which pulse width an angle needs, and how many LEDC ticks that pulse is. The processor decides
// WHEN to move the servo; the board glue (src/main.cpp) only writes the ticks to its own LEDC channel.
//
// Every number comes from a ServoConfig, which the firmware fills from the generated config.h (ServoConfig::from_project())
// and the host tests fill by hand.
#ifndef CHESSBOT_SERVO_H
#define CHESSBOT_SERVO_H

#include <stdint.h>

#include "project_headers.h"

namespace chessbot {

struct ServoConfig {
  uint32_t pwm_hz;           // electrical.servo.pwm_frequency_hz
  uint8_t resolution_bits;   // electrical.servo.pwm_resolution_bits
  uint16_t pulse_min_us;     // electrical.servo.pulse_at_0_deg_us (the shortest pulse the servo is ever given)
  uint16_t pulse_max_us;     // electrical.servo.pulse_at_180_deg_us (the longest pulse)
  double angle_min_deg;      // electrical.servo.angle_min_deg: a GRIP below it is error:2
  double angle_max_deg;      // electrical.servo.angle_max_deg: a GRIP above it is error:2

  // The values of the generated config.h.
  static ServoConfig from_project();

  // S of a GRIP is inside the allowed range (inclusive).
  bool angle_allowed(double angle_deg) const;
  // The pulse width for an angle: pulse_min_us at 0 degrees, pulse_max_us at 180, linear in between. The angle is
  // clamped to the allowed range first, so the result never leaves [pulse_min_us, pulse_max_us].
  double pulse_us(double angle_deg) const;
  // The same pulse as LEDC duty ticks: pulse width / PWM period x 2^resolution_bits, rounded to the nearest tick.
  uint32_t duty_ticks(double angle_deg) const;
};

}  // namespace chessbot

#endif  // CHESSBOT_SERVO_H

#include "servo.h"

#include "project_headers.h"

namespace chessbot {

namespace {
// The servo pulses map 0 to 180 degrees (SPEC 4.2): the span of the two pulse keys.
constexpr double kServoSpanDeg = 180.0;
constexpr double kMicrosecondsPerSecond = 1000000.0;
}  // namespace

ServoConfig ServoConfig::from_project() {
  ServoConfig config;
  config.pwm_hz = config::kServoPwmHz;
  config.resolution_bits = config::kServoPwmResolutionBits;
  config.pulse_min_us = config::kServoPulseMinUs;
  config.pulse_max_us = config::kServoPulseMaxUs;
  config.angle_min_deg = config::kServoAngleMinDeg;
  config.angle_max_deg = config::kServoAngleMaxDeg;
  return config;
}

bool ServoConfig::angle_allowed(double angle_deg) const { return angle_deg >= angle_min_deg && angle_deg <= angle_max_deg; }

double ServoConfig::pulse_us(double angle_deg) const {
  const double angle = angle_deg < angle_min_deg ? angle_min_deg : (angle_deg > angle_max_deg ? angle_max_deg : angle_deg);
  return pulse_min_us + (static_cast<double>(pulse_max_us) - pulse_min_us) * angle / kServoSpanDeg;
}

uint32_t ServoConfig::duty_ticks(double angle_deg) const {
  const double full_scale = static_cast<double>(1UL << resolution_bits);  // the LEDC counter has 2^bits steps per period
  const double ticks = pulse_us(angle_deg) * static_cast<double>(pwm_hz) * full_scale / kMicrosecondsPerSecond;
  return static_cast<uint32_t>(ticks + 0.5);
}

}  // namespace chessbot

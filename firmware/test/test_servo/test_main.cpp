// Stage 4b-2, S3: the gripper servo. ServoConfig (angle range, pulse width, LEDC ticks) and GRIP through the command
// processor (docs/SPEC.md 4.2, 5.1, 5.2, 10.2). Every expected number is typed out here by hand and NOT computed with the
// code under test: with 50 Hz and 16 bits one tick is 1 / (50 * 65536) s = 0.30518 us, so a pulse of P us is P * 3.2768 ticks.
#include <string>
#include <unity.h>
#include <vector>

#include "command_processor.h"
#include "config.h"
#include "motion.h"
#include "protocol.h"
#include "servo.h"
#include "z_axis.h"

namespace protocol = chessbot::protocol;
using chessbot::CommandProcessor;
using chessbot::ServoConfig;

namespace chessbot {
struct CommandProcessorTestPeer {
  static void set_homed(CommandProcessor& processor) {
    processor.state_.set_homed_z(true);
    processor.state_.set_homed_joints(true);
  }
};
}  // namespace chessbot

void setUp(void) {}
void tearDown(void) {}

namespace {

// 50 Hz, 16 bits, 500 to 2500 us for 0 to 180 degrees, GRIP allowed from 10 to 170 degrees.
ServoConfig hand_servo() {
  ServoConfig config;
  config.pwm_hz = 50;
  config.resolution_bits = 16;
  config.pulse_min_us = 500;
  config.pulse_max_us = 2500;
  config.angle_min_deg = 10.0;
  config.angle_max_deg = 170.0;
  return config;
}

// The same hardware, the whole 0 to 180 range allowed.
ServoConfig full_range_servo() {
  ServoConfig config = hand_servo();
  config.angle_min_deg = 0.0;
  config.angle_max_deg = 180.0;
  return config;
}

struct FakeSink : chessbot::ResponseSink {
  std::vector<std::string> lines;
  void write_line(const char* line) override { lines.push_back(line); }
};

struct FakeHardware : chessbot::HardwareOps {
  std::vector<std::string> events;  // every call that is not a limit read: "servo=4915", "drivers=0", "halt", ...
  std::vector<uint32_t> servo_ticks;
  bool running = false;
  void set_drivers_enabled(bool enabled) override { events.push_back(enabled ? "drivers=1" : "drivers=0"); }
  void halt_motion_outputs() override { events.push_back("halt"); }
  void stop_joint_pulses() override { events.push_back("pulses"); }
  bool start_joint_move(const chessbot::JointMove&) override {
    running = true;
    return true;
  }
  bool joints_running() override { return running; }
  int32_t joint_steps_issued(uint8_t) override { return 0; }
  void drive_z(chessbot::ZDrive drive, uint8_t duty_percent) override {
    events.push_back("z" + std::to_string(static_cast<int>(drive)) + ":" + std::to_string(duty_percent));
  }
  bool limit_actuated(chessbot::ZLimit) override { return false; }  // Z is somewhere in the middle
  void set_servo_duty(uint32_t duty_ticks) override {
    servo_ticks.push_back(duty_ticks);
    events.push_back("servo=" + std::to_string(duty_ticks));
  }
};

struct Bench {
  FakeSink sink;
  FakeHardware hardware;
  CommandProcessor processor;
  uint32_t now = 0;
  explicit Bench(const ServoConfig& servo = hand_servo())
      : processor(&sink, &hardware, chessbot::MotionConfig::from_project(), chessbot::ZConfig::from_project(), servo) {}

  std::vector<std::string> send(const char* line) {
    sink.lines.clear();
    processor.handle_line(line, now);
    return sink.lines;
  }
};

void expect(const std::vector<std::string>& got, std::initializer_list<const char*> want, const char* what) {
  bool same = got.size() == want.size();
  size_t i = 0;
  for (const char* expected : want) {
    same = same && i < got.size() && got[i++] == expected;
  }
  if (!same) {
    std::string message = std::string(what) + ": got [";
    for (const std::string& line : got) message += line + "|";
    message += "]";
    TEST_FAIL_MESSAGE(message.c_str());
  }
}

}  // namespace

// ---- ServoConfig ---------------------------------------------------------------------------------------------------

void test_the_pulse_is_linear_from_the_pulse_at_0_to_the_pulse_at_180() {
  const ServoConfig servo = full_range_servo();
  TEST_ASSERT_DOUBLE_WITHIN(0.001, 500.0, servo.pulse_us(0.0));
  TEST_ASSERT_DOUBLE_WITHIN(0.001, 1000.0, servo.pulse_us(45.0));
  TEST_ASSERT_DOUBLE_WITHIN(0.001, 1500.0, servo.pulse_us(90.0));
  TEST_ASSERT_DOUBLE_WITHIN(0.001, 2500.0, servo.pulse_us(180.0));
}

void test_the_duty_ticks_at_50_hz_and_16_bits() {
  const ServoConfig servo = full_range_servo();
  TEST_ASSERT_EQUAL_UINT32(1638, servo.duty_ticks(0.0));     // 500 us  * 3.2768 = 1638.4
  TEST_ASSERT_EQUAL_UINT32(3277, servo.duty_ticks(45.0));    // 1000 us * 3.2768 = 3276.8, rounded to the nearest tick
  TEST_ASSERT_EQUAL_UINT32(4915, servo.duty_ticks(90.0));    // 1500 us * 3.2768 = 4915.2
  TEST_ASSERT_EQUAL_UINT32(8192, servo.duty_ticks(180.0));   // 2500 us * 3.2768 = 8192 exactly
}

void test_the_ticks_follow_the_resolution_and_the_frequency() {
  ServoConfig servo = full_range_servo();
  servo.resolution_bits = 12;  // 1500 us * 50 Hz * 4096 / 1e6 = 307.2
  TEST_ASSERT_EQUAL_UINT32(307, servo.duty_ticks(90.0));
  servo.pwm_hz = 100;  // twice the frequency, twice the ticks for the same pulse: 614.4
  TEST_ASSERT_EQUAL_UINT32(614, servo.duty_ticks(90.0));
}

void test_the_pulse_follows_the_pulse_limits() {
  ServoConfig servo = full_range_servo();
  servo.pulse_min_us = 600;
  servo.pulse_max_us = 2400;
  TEST_ASSERT_DOUBLE_WITHIN(0.001, 600.0, servo.pulse_us(0.0));
  TEST_ASSERT_DOUBLE_WITHIN(0.001, 1500.0, servo.pulse_us(90.0));
  TEST_ASSERT_DOUBLE_WITHIN(0.001, 2400.0, servo.pulse_us(180.0));
}

void test_the_allowed_range_is_inclusive_at_both_ends() {
  const ServoConfig servo = hand_servo();  // 10 to 170
  TEST_ASSERT_TRUE(servo.angle_allowed(10.0));
  TEST_ASSERT_TRUE(servo.angle_allowed(90.0));
  TEST_ASSERT_TRUE(servo.angle_allowed(170.0));
  TEST_ASSERT_TRUE(!servo.angle_allowed(9.99));
  TEST_ASSERT_TRUE(!servo.angle_allowed(170.01));
  TEST_ASSERT_TRUE(!servo.angle_allowed(0.0));
  TEST_ASSERT_TRUE(!servo.angle_allowed(180.0));
}

void test_an_angle_outside_the_range_never_gives_a_pulse_outside_the_limits() {
  const ServoConfig servo = hand_servo();  // 10 to 170: 500 + 2000 * 10 / 180 = 611.11 and 500 + 2000 * 170 / 180 = 2388.89
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 611.11, servo.pulse_us(0.0));
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 2388.89, servo.pulse_us(180.0));
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 611.11, servo.pulse_us(-50.0));
}

void test_the_project_values_are_a_servo_that_can_be_driven() {
  const ServoConfig servo = ServoConfig::from_project();
  TEST_ASSERT_TRUE(servo.pulse_min_us < servo.pulse_max_us);
  TEST_ASSERT_TRUE(servo.angle_min_deg < servo.angle_max_deg);
  TEST_ASSERT_TRUE(servo.angle_allowed(servo.angle_min_deg) && servo.angle_allowed(servo.angle_max_deg));
  // The longest pulse is shorter than the PWM period, so the duty stays below the full scale.
  const double period_us = 1000000.0 / static_cast<double>(servo.pwm_hz);
  TEST_ASSERT_TRUE(static_cast<double>(servo.pulse_max_us) < period_us);
  TEST_ASSERT_TRUE(servo.duty_ticks(servo.angle_max_deg) < (1UL << servo.resolution_bits));
  TEST_ASSERT_TRUE(servo.duty_ticks(servo.angle_min_deg) < servo.duty_ticks(servo.angle_max_deg));
}

// ---- GRIP through the processor ------------------------------------------------------------------------------------------

void test_grip_answers_ok_at_once_and_sets_the_pulse_of_the_angle() {
  Bench bench;
  expect(bench.send("GRIP S=90"), {"ok"}, "GRIP S=90");  // no done: the PC waits the settle time itself
  TEST_ASSERT_EQUAL_INT(1, bench.hardware.servo_ticks.size());
  TEST_ASSERT_EQUAL_UINT32(4915, bench.hardware.servo_ticks[0]);
  expect(bench.send("GRIP S=45"), {"ok"}, "GRIP S=45");
  TEST_ASSERT_EQUAL_UINT32(3277, bench.hardware.servo_ticks[1]);
  expect(bench.send("GRIP S=45.5"), {"ok"}, "GRIP S=45.5 (a fractional angle)");
  TEST_ASSERT_EQUAL_UINT32(3295, bench.hardware.servo_ticks[2]);  // 500 + 2000 * 45.5 / 180 = 1005.56 us * 3.2768 = 3295.0
}

void test_an_angle_outside_the_servo_range_is_error_2_and_the_servo_does_not_move() {
  Bench bench;  // range 10 to 170
  expect(bench.send("GRIP S=9.9"), {"error:2"}, "below the range");
  expect(bench.send("GRIP S=170.1"), {"error:2"}, "above the range");
  expect(bench.send("GRIP S=0"), {"error:2"}, "0 is outside this range");
  TEST_ASSERT_TRUE(bench.hardware.servo_ticks.empty());
  expect(bench.send("GRIP S=10"), {"ok"}, "the lower limit itself");
  expect(bench.send("GRIP S=170"), {"ok"}, "the upper limit itself");
  TEST_ASSERT_EQUAL_INT(2, bench.hardware.servo_ticks.size());
}

void test_the_protocol_range_still_applies_when_the_servo_range_is_wider() {
  Bench bench(full_range_servo());
  expect(bench.send("GRIP S=181"), {"error:2"}, "above the protocol maximum");
  expect(bench.send("GRIP S=-1"), {"error:2"}, "below the protocol minimum");
  expect(bench.send("GRIP"), {"error:2"}, "no angle");
  expect(bench.send("GRIP S=abc"), {"error:2"}, "not a number");
  TEST_ASSERT_TRUE(bench.hardware.servo_ticks.empty());
  expect(bench.send("GRIP S=0"), {"ok"}, "0");
  expect(bench.send("GRIP S=180"), {"ok"}, "180");
  TEST_ASSERT_EQUAL_UINT32(1638, bench.hardware.servo_ticks[0]);
  TEST_ASSERT_EQUAL_UINT32(8192, bench.hardware.servo_ticks[1]);
}

void test_grip_needs_neither_the_drivers_nor_homing_nor_z_at_top() {
  Bench bench;
  expect(bench.send("DISABLE"), {"ok"}, "DISABLE");  // drivers off, not homed, Z in the middle
  expect(bench.send("GRIP S=90"), {"ok"}, "GRIP");
  TEST_ASSERT_EQUAL_INT(1, bench.hardware.servo_ticks.size());
}

void test_grip_touches_nothing_but_the_servo() {
  Bench bench;
  bench.hardware.events.clear();
  bench.send("GRIP S=90");
  TEST_ASSERT_EQUAL_INT(1, bench.hardware.events.size());  // only "servo=..."
  TEST_ASSERT_TRUE(bench.processor.queue().empty());
  TEST_ASSERT_TRUE(!bench.processor.state().homed());
  TEST_ASSERT_TRUE(!bench.processor.state().estop());
}

void test_grip_during_a_running_move_does_not_wait_and_does_not_disturb_the_queue() {
  Bench bench;
  chessbot::CommandProcessorTestPeer::set_homed(bench.processor);
  chessbot::Command move(protocol::Cmd::kMOVE);
  TEST_ASSERT_TRUE(bench.processor.try_enqueue(move));
  const int queued = bench.processor.queue().size();
  expect(bench.send("GRIP S=90"), {"ok"}, "GRIP while a MOVE is queued");
  TEST_ASSERT_EQUAL_INT(queued, bench.processor.queue().size());
}

void test_grip_in_an_estop_is_error_5_and_error_2_still_comes_first() {
  Bench bench;
  bench.send("ESTOP");
  bench.hardware.servo_ticks.clear();
  expect(bench.send("GRIP S=90"), {"error:5"}, "in range, in ESTOP");
  expect(bench.send("GRIP S=5"), {"error:2"}, "out of range wins over ESTOP (check 2 before check 3)");
  expect(bench.send("GRIP S=999"), {"error:2"}, "out of range wins over ESTOP");
  TEST_ASSERT_TRUE(bench.hardware.servo_ticks.empty());
  expect(bench.send("RESET"), {"ok"}, "RESET");
  expect(bench.send("GRIP S=90"), {"ok"}, "after RESET");
}

void test_a_heartbeat_timeout_and_an_estop_leave_the_servo_where_it_is() {
  Bench bench;
  bench.send("GRIP S=90");
  bench.send("PING");
  bench.hardware.events.clear();
  bench.processor.tick(chessbot::config::kHeartbeatTimeoutMs + 1);
  bench.send("ESTOP");
  for (const std::string& event : bench.hardware.events) TEST_ASSERT_TRUE(event.rfind("servo", 0) != 0);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_the_pulse_is_linear_from_the_pulse_at_0_to_the_pulse_at_180);
  RUN_TEST(test_the_duty_ticks_at_50_hz_and_16_bits);
  RUN_TEST(test_the_ticks_follow_the_resolution_and_the_frequency);
  RUN_TEST(test_the_pulse_follows_the_pulse_limits);
  RUN_TEST(test_the_allowed_range_is_inclusive_at_both_ends);
  RUN_TEST(test_an_angle_outside_the_range_never_gives_a_pulse_outside_the_limits);
  RUN_TEST(test_the_project_values_are_a_servo_that_can_be_driven);
  RUN_TEST(test_grip_answers_ok_at_once_and_sets_the_pulse_of_the_angle);
  RUN_TEST(test_an_angle_outside_the_servo_range_is_error_2_and_the_servo_does_not_move);
  RUN_TEST(test_the_protocol_range_still_applies_when_the_servo_range_is_wider);
  RUN_TEST(test_grip_needs_neither_the_drivers_nor_homing_nor_z_at_top);
  RUN_TEST(test_grip_touches_nothing_but_the_servo);
  RUN_TEST(test_grip_during_a_running_move_does_not_wait_and_does_not_disturb_the_queue);
  RUN_TEST(test_grip_in_an_estop_is_error_5_and_error_2_still_comes_first);
  RUN_TEST(test_a_heartbeat_timeout_and_an_estop_leave_the_servo_where_it_is);
  return UNITY_END();
}

// Stage 4b-4, S5: HOME and the heartbeat through the command processor (docs/SPEC.md 5.1, 5.2, 5.3, 10.2).
// A fake ADS1115 sits behind the fake hardware, the Z carriage is two fake switches, and time is a counter the tests advance one
// millisecond at a time. Every rule below is typed out here, not read back from the code under test.
#include <string>
#include <unity.h>
#include <vector>

#include "command_processor.h"
#include "config.h"
#include "protocol.h"
#include "sensors.h"

namespace protocol = chessbot::protocol;
using chessbot::CommandProcessor;
using chessbot::SensorConfig;
using chessbot::ZConfig;

void setUp(void) {}
void tearDown(void) {}

namespace {

constexpr uint8_t kBeta = 0;
constexpr uint8_t kAlpha = 1;
constexpr uint8_t kVdd = 2;

struct FakeChip : chessbot::I2cBus {
  double volts[4] = {0.0, 0.0, 0.0, 0.0};
  bool present = true;
  uint16_t config = 0x8583;
  uint16_t conversion = 0;
  bool write_register(uint8_t, uint8_t reg, uint16_t value) override {
    if (!present) return false;
    if (reg == 1) {
      const int channel = ((value >> 12) & 7) - 4;
      const double raw = volts[channel] / 4.096 * 32768.0;
      conversion = static_cast<uint16_t>(static_cast<int16_t>(raw + (raw >= 0 ? 0.5 : -0.5)));
      config = static_cast<uint16_t>(value | 0x8000);
    }
    return true;
  }
  bool read_register(uint8_t, uint8_t reg, uint16_t* value) override {
    if (!present) return false;
    *value = reg == 0 ? conversion : config;
    return true;
  }
  void healthy() {
    present = true;
    volts[kVdd] = 3.3;
    volts[kAlpha] = 1.65;  // r = 0.5  -> 180 degrees
    volts[kBeta] = 0.825;  // r = 0.25 -> 90 degrees
  }
};

struct FakeSink : chessbot::ResponseSink {
  std::vector<std::string> lines;
  void write_line(const char* line) override { lines.push_back(line); }
};

struct FakeHardware : chessbot::HardwareOps {
  FakeChip chip;
  bool provide_bus = true;
  std::vector<std::string> events;  // "drivers=0", "halt", "pulses", "decelerate", "origin:0:<steps>", "raise:30", "brake:100", ...
  bool top = true, bottom = false;  // the RAW switches: the carriage rests on the top switch
  uint32_t now = 0;
  uint32_t rest_at = 0;             // the joints are running until this time (set by a test)
  int32_t steps[2] = {0, 0};
  int origin_calls = 0;
  void set_drivers_enabled(bool enabled) override { events.push_back(enabled ? "drivers=1" : "drivers=0"); }
  void halt_motion_outputs() override { events.push_back("halt"); }
  void stop_joint_pulses() override {
    events.push_back("pulses");
    rest_at = 0;
  }
  void decelerate_joints() override {
    events.push_back("decelerate");
    // a ramp down takes the time the test gave it (rest_at); nothing more is started
  }
  bool start_joint_move(const chessbot::JointMove& move) override {
    events.push_back("start");
    (void)move;
    return true;
  }
  bool joints_running() override { return now < rest_at; }
  int32_t joint_steps_issued(uint8_t joint) override { return steps[joint]; }
  void set_joint_origin(uint8_t joint, int32_t value) override {
    ++origin_calls;
    steps[joint] = value;
    events.push_back("origin:" + std::to_string(joint) + ":" + std::to_string(value));
  }
  void drive_z(chessbot::ZDrive drive, uint8_t duty_percent) override {
    static const char* const names[] = {"coast", "raise", "lower", "brake"};
    events.push_back(std::string(names[static_cast<int>(drive)]) + ":" + std::to_string(duty_percent));
  }
  bool limit_actuated(chessbot::ZLimit limit) override { return limit == chessbot::ZLimit::kTop ? top : bottom; }
  chessbot::I2cBus* i2c_bus() override { return provide_bus ? &chip : nullptr; }
  int count(const std::string& event) const {
    int n = 0;
    for (const std::string& e : events) n += e == event ? 1 : 0;
    return n;
  }
  bool has_prefix(const std::string& prefix) const {
    for (const std::string& e : events) {
      if (e.rfind(prefix, 0) == 0) return true;
    }
    return false;
  }
};

// 5000 ms full travel, timeout 7500 ms, HOME's Z phase 15000 ms at duty 30, 8 ms debounce, reversal settle 200 ms.
ZConfig z_config(uint32_t full_travel_ms = 5000) {
  ZConfig config;
  config.full_travel_ms = full_travel_ms;
  config.timeout_factor = 1.5f;
  config.debounce_ms = 8;
  config.duty_start_percent = 40;
  config.duty_peak_percent = 70;
  config.duty_ramp_ms = 500;
  config.duty_eased_percent = 40;
  config.ease_after_travel_percent = 80;
  config.reversal_settle_ms = 200;
  config.home_duty_percent = 30;
  config.home_timeout_factor = 3.0f;
  return config;
}

SensorConfig hand_sensors() {
  SensorConfig config;
  config.enabled = true;
  config.alpha_channel = kAlpha;
  config.beta_channel = kBeta;
  config.vdd_channel = kVdd;
  config.r_min = 0.02;
  config.r_max = 0.98;
  config.vdd_min_v = 2.5;
  config.average_samples = 2;
  config.no_answer_ms = 500;
  config.data_rate_sps = 128;
  config.k[chessbot::kJointAlpha] = 1.0;
  config.k[chessbot::kJointBeta] = 1.0;
  config.b_deg[chessbot::kJointAlpha] = 0.0;
  config.b_deg[chessbot::kJointBeta] = 0.0;
  return config;
}

chessbot::MotionConfig motion_config(bool bench) {
  chessbot::MotionConfig config = chessbot::MotionConfig::from_project();
  config.limits_configured = false;
  config.bench_move_without_homing = bench;
  return config;
}

struct Bench {
  FakeSink sink;
  FakeHardware hardware;
  CommandProcessor processor;
  uint32_t now = 100;
  static FakeHardware& prepared(FakeHardware& hardware, bool provide_bus) {
    hardware.chip.healthy();
    hardware.provide_bus = provide_bus;
    return hardware;
  }
  explicit Bench(bool provide_bus = true, bool bench_flag = false, const ZConfig& z = z_config())
      : hardware(),
        processor(&sink, &prepared(hardware, provide_bus), motion_config(bench_flag), z, chessbot::ServoConfig::from_project(),
                  hand_sensors(), chessbot::Ads1115Config::from_project()) {
    run(300);  // Z reads TOP, a first sensor reading exists
    sink.lines.clear();
    hardware.events.clear();
  }
  // The main loop for ``ms`` milliseconds; returns every line sent meanwhile.
  std::vector<std::string> run(uint32_t ms) {
    std::vector<std::string> sent;
    for (uint32_t i = 0; i < ms; ++i) {
      ++now;
      hardware.now = now;
      processor.poll_sensors(now);
      processor.poll_z(now);
      processor.poll_motion();
      processor.tick(now);
      sent.insert(sent.end(), sink.lines.begin(), sink.lines.end());
      sink.lines.clear();
    }
    return sent;
  }
  std::vector<std::string> send(const char* line) {
    sink.lines.clear();
    hardware.now = now;
    processor.handle_line(line, now);
    std::vector<std::string> sent = sink.lines;
    sink.lines.clear();
    return sent;
  }
  // The carriage goes to the bottom switch (it leaves the top one first); a LIMIT_Z does not fire because the top release comes
  // with a lowering command in the real sequence, so tests call this before the processor has seen Z at TOP.
  void carriage_at_bottom() {
    hardware.top = false;
    hardware.bottom = true;
  }
};

bool same(const std::vector<std::string>& got, std::initializer_list<const char*> want) {
  if (got.size() != want.size()) return false;
  size_t i = 0;
  for (const char* expected : want) {
    if (got[i++] != expected) return false;
  }
  return true;
}

void expect(const std::vector<std::string>& got, std::initializer_list<const char*> want, const char* what) {
  if (!same(got, want)) {
    std::string message = std::string(what) + ": got [";
    for (const std::string& line : got) message += line + "|";
    message += "]";
    TEST_FAIL_MESSAGE(message.c_str());
  }
}

// A bench whose carriage starts at the BOTTOM, settled there: Z reads BOTTOM.
struct BottomBench : Bench {
  BottomBench() : Bench(true, false, z_config()) {}
};

// Start with Z at BOTTOM: build, then release the top switch the way a ZDOWN would, and let it reach the bottom.
void lower_to_bottom(Bench& bench) {
  bench.send("ZDOWN");
  bench.hardware.top = false;
  bench.run(100);
  bench.hardware.bottom = true;
  bench.run(50);
  bench.send("ENABLE");
  bench.hardware.events.clear();
  bench.sink.lines.clear();
}

}  // namespace

// ---- HOME Z ---------------------------------------------------------------------------------------------------------

void test_home_z_with_z_at_top_is_ok_and_done_at_once_and_homes_z_only() {
  Bench bench;
  expect(bench.send("HOME Z"), {"ok", "done"}, "HOME Z at TOP");
  TEST_ASSERT_TRUE(bench.processor.state().homed_z());
  TEST_ASSERT_TRUE(!bench.processor.state().homed_joints() && !bench.processor.state().homed());
  TEST_ASSERT_EQUAL_INT(0, bench.hardware.origin_calls);
}

void test_home_z_from_the_bottom_raises_at_the_homing_duty_until_the_top_switch_then_is_done() {
  Bench bench;
  lower_to_bottom(bench);
  expect(bench.send("HOME Z"), {"ok"}, "HOME Z from the bottom");
  TEST_ASSERT_TRUE(bench.hardware.has_prefix("raise:30"));  // the slow constant duty, not the 40 % of a ZUP
  TEST_ASSERT_TRUE(!bench.hardware.has_prefix("raise:40"));
  bench.hardware.bottom = false;
  expect(bench.run(1000), {}, "still going up");
  TEST_ASSERT_TRUE(bench.hardware.has_prefix("raise:30") && !bench.hardware.has_prefix("raise:4") && !bench.hardware.has_prefix("raise:5"));
  TEST_ASSERT_TRUE(!bench.processor.state().homed_z());
  bench.hardware.top = true;
  expect(bench.run(30), {"done"}, "the top switch");
  TEST_ASSERT_TRUE(bench.processor.state().homed_z());
}

void test_home_clears_the_homed_flags_it_is_about_to_set_again() {
  Bench bench;
  bench.send("HOME Z");
  TEST_ASSERT_TRUE(bench.processor.state().homed_z());
  lower_to_bottom(bench);  // (ZDOWN does not touch the homed flag: it stays set)
  bench.send("HOME Z");
  TEST_ASSERT_TRUE(!bench.processor.state().homed_z());  // while Z is on its way up it is not homed
}

void test_the_z_phase_of_home_times_out_after_the_home_factor_not_the_zup_timeout() {
  Bench bench;
  lower_to_bottom(bench);
  bench.send("HOME Z");
  bench.hardware.bottom = false;
  expect(bench.run(7600), {}, "a ZUP would have timed out by now (7500 ms)");
  expect(bench.run(7400 - 1), {}, "not yet: 3.0 x 5000 ms = 15000 ms");
  expect(bench.run(1), {"!alarm:Z_TIMEOUT"}, "the home timeout");
  TEST_ASSERT_TRUE(!bench.processor.state().homed_z() && !bench.processor.state().homed());
  TEST_ASSERT_TRUE(bench.hardware.has_prefix("brake:100"));
  expect(bench.run(30000), {}, "no done, ever");
}

// ---- the joint part ---------------------------------------------------------------------------------------------------

void test_a_full_home_from_the_bottom_does_z_first_then_sets_the_origin_from_the_sensors_and_only_then_sends_done() {
  Bench bench;
  lower_to_bottom(bench);
  expect(bench.send("HOME"), {"ok"}, "HOME");
  TEST_ASSERT_EQUAL_INT(0, bench.hardware.origin_calls);  // Z first
  bench.hardware.bottom = false;
  bench.run(500);
  TEST_ASSERT_EQUAL_INT(0, bench.hardware.origin_calls);
  bench.hardware.top = true;
  const std::vector<std::string> sent = bench.run(1000);
  expect(sent, {"done"}, "the one done of the whole HOME");
  const chessbot::MotionConfig motion = motion_config(false);
  TEST_ASSERT_EQUAL_INT(2, bench.hardware.origin_calls);
  TEST_ASSERT_TRUE(bench.hardware.count("origin:0:" + std::to_string(chessbot::angle_to_steps(motion, 180.0))) == 1);  // alpha r = 0.5
  TEST_ASSERT_TRUE(bench.hardware.count("origin:1:" + std::to_string(chessbot::angle_to_steps(motion, 90.0))) == 1);   // beta r = 0.25
  TEST_ASSERT_TRUE(bench.processor.state().homed());
  TEST_ASSERT_TRUE(!bench.hardware.has_prefix("start"));  // no joint motion at all
  TEST_ASSERT_TRUE(!bench.hardware.has_prefix("halt") && !bench.hardware.has_prefix("drivers="));
}

void test_the_origin_makes_pos_report_the_sensor_angles_as_the_commanded_angles_and_the_matching_steps() {
  Bench bench;
  bench.send("HOME AB");
  bench.run(1000);
  const chessbot::MotionConfig motion = motion_config(false);
  const std::vector<std::string> reply = bench.send("POS");
  TEST_ASSERT_EQUAL_INT(2, reply.size());
  const std::string want = "POS A=180 B=90 SA=180 SB=90 NA=" + std::to_string(chessbot::angle_to_steps(motion, 180.0)) +
                           " NB=" + std::to_string(chessbot::angle_to_steps(motion, 90.0)) + " Z=TOP";
  TEST_ASSERT_EQUAL_STRING(want.c_str(), reply[0].c_str());
}

void test_home_ab_with_z_at_top_needs_no_z_phase() {
  Bench bench;
  expect(bench.send("HOME AB"), {"ok"}, "HOME AB");
  TEST_ASSERT_TRUE(!bench.hardware.has_prefix("raise"));
  expect(bench.run(1000), {"done"}, "done after the origin");
  TEST_ASSERT_TRUE(bench.processor.state().homed_joints());
  TEST_ASSERT_TRUE(!bench.processor.state().homed_z());  // Z was not homed by it: HOME AB does not touch Z
}

void test_home_does_not_use_a_reading_that_was_taken_while_the_joints_were_still_moving() {
  Bench bench;
  bench.hardware.chip.volts[kAlpha] = 3.3 * 0.10;  // r = 0.10 -> 36 degrees: where the arm still is while it moves
  bench.run(200);  // a reading of the moving arm exists
  bench.hardware.rest_at = bench.now + 600;  // the joints are running and, after the controlled stop, at rest 600 ms from now
  expect(bench.send("HOME AB"), {"ok"}, "HOME AB");
  TEST_ASSERT_EQUAL_INT(1, bench.hardware.count("decelerate"));
  bench.run(599);
  TEST_ASSERT_EQUAL_INT(0, bench.hardware.origin_calls);  // not at rest: no origin, although a reading exists
  bench.hardware.chip.volts[kAlpha] = 1.65;  // at the moment of rest the arm is where r = 0.5 (180 degrees)
  bench.run(1);
  bench.run(1000);
  TEST_ASSERT_EQUAL_INT(2, bench.hardware.origin_calls);
  const chessbot::MotionConfig motion = motion_config(false);
  TEST_ASSERT_TRUE(bench.hardware.count("origin:0:" + std::to_string(chessbot::angle_to_steps(motion, 180.0))) == 1);  // never the 36 degrees
}

void test_the_reading_needs_a_whole_block_of_scans_after_the_rest_plus_the_scan_in_progress() {
  Bench bench;  // average_samples is 2 in the hand config
  bench.send("HOME AB");
  // The scans are about 25 ms each at 128 samples per second with three channels, so the origin needs more than 3 scans = 75 ms.
  expect(bench.run(30), {}, "too early");
  TEST_ASSERT_EQUAL_INT(0, bench.hardware.origin_calls);
  expect(bench.run(1000), {"done"}, "then it comes");
}

void test_a_new_home_stops_the_joints_with_their_ramp_clears_the_queue_and_cancels_a_pending_wait() {
  Bench bench(true, true);  // BENCH ONLY: a MOVE needs no homing here
  expect(bench.send("MOVE A=90 B=45 F=20"), {"ok"}, "MOVE");
  expect(bench.send("WAIT"), {"ok"}, "WAIT");
  bench.hardware.events.clear();
  expect(bench.send("HOME Z"), {"ok", "done"}, "HOME Z");
  TEST_ASSERT_EQUAL_INT(1, bench.hardware.count("decelerate"));
  TEST_ASSERT_TRUE(bench.processor.queue().empty());
  expect(bench.run(2000), {}, "the WAIT never gets its done");
}

void test_home_never_touches_the_drivers_and_never_enables_them() {
  Bench bench;
  bench.send("DISABLE");
  bench.hardware.events.clear();
  expect(bench.send("HOME Z"), {"ok", "done"}, "HOME Z with the drivers disabled");
  expect(bench.send("HOME"), {"error:6"}, "HOME");
  expect(bench.send("HOME AB"), {"error:6"}, "HOME AB");
  expect(bench.send("HOME Z AB"), {"error:6"}, "HOME Z AB");
  TEST_ASSERT_TRUE(!bench.processor.state().drivers_enabled());
  TEST_ASSERT_TRUE(!bench.hardware.has_prefix("drivers="));
}

// ---- the gates ----------------------------------------------------------------------------------------------------------

void test_home_ab_is_error_4_unless_z_is_at_top_but_a_home_with_z_takes_z_there_itself() {
  Bench bench;
  lower_to_bottom(bench);
  expect(bench.send("HOME AB"), {"error:4"}, "HOME AB with Z at the bottom");
  expect(bench.send("HOME"), {"ok"}, "HOME takes Z to the top itself");
  expect(bench.send("HOME Z AB"), {"ok"}, "so does HOME Z AB");
}

void test_a_home_that_moves_the_joints_is_error_4_without_usable_sensors_but_home_z_is_not() {
  {
    Bench bench(false);  // no I2C bus: the sensors are disabled
    expect(bench.send("HOME"), {"error:4"}, "HOME, sensors disabled");
    expect(bench.send("HOME AB"), {"error:4"}, "HOME AB, sensors disabled");
    expect(bench.send("HOME Z AB"), {"error:4"}, "HOME Z AB, sensors disabled");
    expect(bench.send("HOME Z"), {"ok", "done"}, "HOME Z needs no sensor");
  }
  {
    Bench bench;
    bench.hardware.chip.present = false;
    bench.run(700);  // SENSOR_FAULT
    bench.send("ENABLE");
    expect(bench.send("HOME"), {"error:4"}, "HOME, sensors faulty");
    expect(bench.send("HOME AB"), {"error:4"}, "HOME AB, sensors faulty");
    expect(bench.send("HOME Z"), {"ok", "done"}, "HOME Z, sensors faulty");
  }
}

void test_home_is_error_2_when_z_is_needed_and_its_travel_time_is_not_measured() {
  Bench bench(true, false, z_config(0));
  expect(bench.send("HOME"), {"error:2"}, "HOME");
  expect(bench.send("HOME Z"), {"error:2"}, "HOME Z");
  expect(bench.send("HOME AB"), {"ok"}, "HOME AB needs no Z timeout");
}

void test_a_move_is_error_4_while_a_home_runs_even_with_the_bench_setting_and_ok_after_it() {
  Bench bench(true, true);
  lower_to_bottom(bench);
  bench.send("HOME");
  expect(bench.send("MOVE A=90 B=45 F=20"), {"error:4"}, "MOVE during the Z phase");
  bench.hardware.bottom = false;
  bench.hardware.top = true;
  bench.run(30);  // Z is at the top: the joint part is waiting for a reading at rest
  expect(bench.send("MOVE A=90 B=45 F=20"), {"error:4"}, "MOVE during the joint phase");
  expect(bench.run(1000), {"done"}, "HOME ends");
  expect(bench.send("MOVE A=90 B=45 F=20"), {"ok"}, "MOVE after HOME");
}

void test_after_home_a_move_is_accepted_without_the_bench_setting() {
  Bench bench;  // the SPEC behaviour: a MOVE needs a homed arm
  expect(bench.send("MOVE A=90 B=45 F=20"), {"error:4"}, "before HOME");
  bench.send("HOME Z");
  bench.send("HOME AB");
  bench.run(1000);
  expect(bench.send("MOVE A=90 B=45 F=20"), {"ok"}, "after HOME Z and HOME AB");
}

void test_a_home_while_the_check_order_has_an_estop_is_error_5() {
  Bench bench;
  bench.send("ESTOP");
  expect(bench.send("HOME"), {"error:5"}, "HOME in an ESTOP");
  expect(bench.send("HOME Z"), {"error:5"}, "HOME Z in an ESTOP");
}

// ---- what aborts a HOME: no done, homing stays mandatory ----------------------------------------------------------------

namespace {
void expect_aborted(Bench& bench, const char* what) {
  expect(bench.run(20000), {}, what);  // no done, no origin, no homed flag
  TEST_ASSERT_EQUAL_INT(0, bench.hardware.origin_calls);
  TEST_ASSERT_TRUE(!bench.processor.state().homed());
}
}  // namespace

void test_zstop_aborts_a_home_in_its_z_phase_and_in_its_joint_phase() {
  {
    Bench bench;
    lower_to_bottom(bench);
    bench.send("HOME");
    bench.run(100);
    expect(bench.send("ZSTOP"), {"ok"}, "ZSTOP");
    bench.hardware.bottom = false;
    bench.hardware.top = true;
    expect_aborted(bench, "no done after a ZSTOP in the Z phase");
  }
  {
    Bench bench;
    bench.send("HOME");  // Z is at the top: straight into the joint phase
    bench.run(5);
    expect(bench.send("ZSTOP"), {"ok"}, "ZSTOP");
    expect_aborted(bench, "no done after a ZSTOP in the joint phase");
  }
}

void test_a_new_z_move_replaces_the_z_part_of_a_home_and_that_home_never_completes() {
  Bench bench;
  lower_to_bottom(bench);
  bench.send("HOME");
  bench.hardware.bottom = false;  // Z is on its way up
  bench.run(100);
  expect(bench.send("ZDOWN"), {"ok"}, "ZDOWN");  // the reversal rule applies: braked, then lowering
  bench.run(300);
  bench.hardware.bottom = true;
  expect(bench.run(30), {"done"}, "the ZDOWN's own done, nothing of the HOME");
  expect_aborted(bench, "the HOME is gone");
}

void test_disable_aborts_a_home_that_has_the_joints_to_do_but_not_a_home_z() {
  {
    Bench bench;
    lower_to_bottom(bench);
    bench.send("HOME");
    bench.run(100);
    expect(bench.send("DISABLE"), {"ok"}, "DISABLE");
    TEST_ASSERT_TRUE(bench.hardware.has_prefix("brake:100"));  // aborted as a ZSTOP aborts: Z is stopped
    bench.hardware.bottom = false;
    bench.hardware.top = true;
    expect_aborted(bench, "no done after DISABLE");
  }
  {
    Bench bench;
    lower_to_bottom(bench);
    bench.send("HOME Z");
    bench.run(100);
    expect(bench.send("DISABLE"), {"ok"}, "DISABLE");
    bench.hardware.bottom = false;
    bench.hardware.top = true;
    expect(bench.run(30), {"done"}, "a HOME Z carries on and sends its done");
    TEST_ASSERT_TRUE(bench.processor.state().homed_z());
  }
}

void test_estop_reset_and_every_alarm_abort_a_home() {
  for (int cause = 0; cause < 4; ++cause) {
    Bench bench;
    lower_to_bottom(bench);
    bench.send("HOME");
    bench.run(100);
    if (cause == 0) bench.send("ESTOP");
    if (cause == 1) bench.send("RESET");
    if (cause == 2) {  // both switches actuated: LIMIT_Z
      bench.hardware.top = true;
      bench.hardware.bottom = true;
      bench.run(30);
    }
    if (cause == 3) {  // the heartbeat
      bench.send("PING");
      bench.run(chessbot::config::kHeartbeatTimeoutMs + 100);
    }
    bench.hardware.bottom = false;
    bench.hardware.top = true;
    expect_aborted(bench, "no done");
  }
}

void test_a_sensor_fault_aborts_the_joint_phase_of_a_home_and_the_alarm_is_the_only_answer() {
  Bench bench;
  bench.send("HOME AB");
  bench.hardware.chip.present = false;
  const std::vector<std::string> sent = bench.run(2000);
  expect(sent, {"!alarm:SENSOR_FAULT"}, "the fault, no done");
  TEST_ASSERT_EQUAL_INT(0, bench.hardware.origin_calls);
  TEST_ASSERT_TRUE(!bench.processor.state().homed());
}

void test_a_second_home_replaces_the_first_and_one_done_is_sent() {
  Bench bench;
  lower_to_bottom(bench);
  bench.send("HOME");
  bench.run(100);
  expect(bench.send("HOME"), {"ok"}, "the second HOME");
  bench.hardware.bottom = false;
  bench.hardware.top = true;
  const std::vector<std::string> sent = bench.run(1500);
  expect(sent, {"done"}, "one done for the one HOME that ran to its end");
}

void test_a_home_whose_z_part_replaces_a_running_zdown_obeys_the_reversal_rule() {
  Bench bench;
  bench.send("ZDOWN");
  bench.hardware.top = false;
  bench.run(1000);  // lowering
  bench.hardware.events.clear();
  expect(bench.send("HOME"), {"ok"}, "HOME while ZDOWN runs");
  TEST_ASSERT_EQUAL_STRING("brake:100", bench.hardware.events.empty() ? "" : bench.hardware.events.back().c_str());  // braked, not reversed
  TEST_ASSERT_TRUE(!bench.hardware.has_prefix("raise"));
  bench.run(199);
  TEST_ASSERT_TRUE(!bench.hardware.has_prefix("raise"));
  bench.run(1);
  TEST_ASSERT_TRUE(bench.hardware.count("raise:30") == 1);  // 200 ms later, at the homing duty
}

// ---- the heartbeat ------------------------------------------------------------------------------------------------------

void test_the_heartbeat_is_a_controlled_stop_not_an_estop_and_homing_becomes_mandatory() {
  Bench bench(true, true);
  bench.send("HOME Z");
  bench.send("HOME AB");
  bench.run(1000);
  TEST_ASSERT_TRUE(bench.processor.state().homed());
  bench.send("PING");
  bench.send("MOVE A=90 B=45 F=20");
  bench.send("WAIT");
  bench.hardware.rest_at = bench.now + 1000000;  // the joints are running (and the WAIT is waiting) when the PC goes silent
  bench.hardware.events.clear();
  const std::vector<std::string> sent = bench.run(chessbot::config::kHeartbeatTimeoutMs + 100);
  expect(sent, {"!alarm:HB_TIMEOUT"}, "once");
  TEST_ASSERT_EQUAL_INT(1, bench.hardware.count("decelerate"));  // both joints in one call, with their ramp
  TEST_ASSERT_EQUAL_INT(0, bench.hardware.count("halt"));
  TEST_ASSERT_EQUAL_INT(0, bench.hardware.count("pulses"));
  TEST_ASSERT_TRUE(bench.hardware.has_prefix("brake:100"));  // Z is braked
  TEST_ASSERT_TRUE(!bench.hardware.has_prefix("drivers="));  // the drivers stay enabled
  TEST_ASSERT_TRUE(bench.processor.state().drivers_enabled() && !bench.processor.state().estop());
  TEST_ASSERT_TRUE(!bench.processor.state().homed() && bench.processor.state().alarm_latched(protocol::AlarmCode::kHB_TIMEOUT));
  TEST_ASSERT_TRUE(bench.processor.queue().empty());
  expect(bench.run(10000), {}, "no more alarms and the cancelled WAIT never gets its done");
  expect(bench.send("POS").size() == 2 ? std::vector<std::string>{"x"} : std::vector<std::string>{}, {"x"}, "the device still answers");
}

void test_the_heartbeat_stops_a_running_z_move_and_cancels_its_done() {
  Bench bench;
  bench.send("PING");
  bench.send("ZDOWN");
  bench.hardware.top = false;
  bench.hardware.events.clear();
  bench.run(chessbot::config::kHeartbeatTimeoutMs + 100);
  TEST_ASSERT_TRUE(bench.hardware.has_prefix("brake:100"));
  bench.hardware.bottom = true;
  expect(bench.run(2000), {}, "no done for the ZDOWN, no second alarm");
}

void test_the_heartbeat_waits_for_the_pc_a_ping_rearms_it_and_reset_clears_the_alarm() {
  Bench bench;
  bench.send("PING");
  bench.run(chessbot::config::kHeartbeatTimeoutMs + 100);
  bench.sink.lines.clear();
  expect(bench.send("PING"), {"ok"}, "PING after the alarm");
  TEST_ASSERT_TRUE(bench.processor.watchdog().armed());
  TEST_ASSERT_TRUE(bench.processor.state().alarm_latched(protocol::AlarmCode::kHB_TIMEOUT));  // PING does not clear it: RESET does
  expect(bench.send("RESET"), {"ok"}, "RESET");
  TEST_ASSERT_TRUE(!bench.processor.state().alarm_latched(protocol::AlarmCode::kHB_TIMEOUT));
  const std::vector<std::string> sent = bench.run(chessbot::config::kHeartbeatTimeoutMs + 100);
  expect(sent, {"!alarm:HB_TIMEOUT"}, "armed again, silent again: reported again");
}

void test_a_steady_ping_keeps_the_watchdog_quiet() {
  Bench bench;
  for (int i = 0; i < 20; ++i) {
    bench.send("PING");
    TEST_ASSERT_TRUE(bench.run(chessbot::config::kHeartbeatTimeoutMs - 100).empty());
  }
}

void test_the_heartbeat_in_an_estop_keeps_the_estop_and_adds_its_alarm() {
  Bench bench;
  bench.send("PING");
  expect(bench.send("ESTOP"), {"!alarm:ESTOP"}, "ESTOP");
  expect(bench.run(chessbot::config::kHeartbeatTimeoutMs + 100), {"!alarm:HB_TIMEOUT"}, "heartbeat in the ESTOP");
  TEST_ASSERT_TRUE(bench.processor.state().estop());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_home_z_with_z_at_top_is_ok_and_done_at_once_and_homes_z_only);
  RUN_TEST(test_home_z_from_the_bottom_raises_at_the_homing_duty_until_the_top_switch_then_is_done);
  RUN_TEST(test_home_clears_the_homed_flags_it_is_about_to_set_again);
  RUN_TEST(test_the_z_phase_of_home_times_out_after_the_home_factor_not_the_zup_timeout);
  RUN_TEST(test_a_full_home_from_the_bottom_does_z_first_then_sets_the_origin_from_the_sensors_and_only_then_sends_done);
  RUN_TEST(test_the_origin_makes_pos_report_the_sensor_angles_as_the_commanded_angles_and_the_matching_steps);
  RUN_TEST(test_home_ab_with_z_at_top_needs_no_z_phase);
  RUN_TEST(test_home_does_not_use_a_reading_that_was_taken_while_the_joints_were_still_moving);
  RUN_TEST(test_the_reading_needs_a_whole_block_of_scans_after_the_rest_plus_the_scan_in_progress);
  RUN_TEST(test_a_new_home_stops_the_joints_with_their_ramp_clears_the_queue_and_cancels_a_pending_wait);
  RUN_TEST(test_home_never_touches_the_drivers_and_never_enables_them);
  RUN_TEST(test_home_ab_is_error_4_unless_z_is_at_top_but_a_home_with_z_takes_z_there_itself);
  RUN_TEST(test_a_home_that_moves_the_joints_is_error_4_without_usable_sensors_but_home_z_is_not);
  RUN_TEST(test_home_is_error_2_when_z_is_needed_and_its_travel_time_is_not_measured);
  RUN_TEST(test_a_move_is_error_4_while_a_home_runs_even_with_the_bench_setting_and_ok_after_it);
  RUN_TEST(test_after_home_a_move_is_accepted_without_the_bench_setting);
  RUN_TEST(test_a_home_while_the_check_order_has_an_estop_is_error_5);
  RUN_TEST(test_zstop_aborts_a_home_in_its_z_phase_and_in_its_joint_phase);
  RUN_TEST(test_a_new_z_move_replaces_the_z_part_of_a_home_and_that_home_never_completes);
  RUN_TEST(test_disable_aborts_a_home_that_has_the_joints_to_do_but_not_a_home_z);
  RUN_TEST(test_estop_reset_and_every_alarm_abort_a_home);
  RUN_TEST(test_a_sensor_fault_aborts_the_joint_phase_of_a_home_and_the_alarm_is_the_only_answer);
  RUN_TEST(test_a_second_home_replaces_the_first_and_one_done_is_sent);
  RUN_TEST(test_a_home_whose_z_part_replaces_a_running_zdown_obeys_the_reversal_rule);
  RUN_TEST(test_the_heartbeat_is_a_controlled_stop_not_an_estop_and_homing_becomes_mandatory);
  RUN_TEST(test_the_heartbeat_stops_a_running_z_move_and_cancels_its_done);
  RUN_TEST(test_the_heartbeat_waits_for_the_pc_a_ping_rearms_it_and_reset_clears_the_alarm);
  RUN_TEST(test_a_steady_ping_keeps_the_watchdog_quiet);
  RUN_TEST(test_the_heartbeat_in_an_estop_keeps_the_estop_and_adds_its_alarm);
  return UNITY_END();
}

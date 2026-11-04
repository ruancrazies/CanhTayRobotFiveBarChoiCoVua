// Stage 4b-3, S4: SENSOR_FAULT and the sensor angles of POS through the command processor (docs/SPEC.md 4.3, 5.1, 5.3, 10.2).
// A fake ADS1115 sits behind the fake hardware; time is a counter the tests advance one millisecond at a time.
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

namespace chessbot {
struct CommandProcessorTestPeer {
  static void set_homed(CommandProcessor& processor) {
    processor.state_.set_homed_z(true);
    processor.state_.set_homed_joints(true);
  }
  static DeviceState& state(CommandProcessor& processor) { return processor.state_; }
};
}  // namespace chessbot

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
  std::vector<std::string> events;  // "drivers=0", "halt", "pulses", "decelerate", "brake:100", "lower:40", ...
  bool running = false;
  bool bottom = false;
  void set_drivers_enabled(bool enabled) override { events.push_back(enabled ? "drivers=1" : "drivers=0"); }
  void halt_motion_outputs() override {
    events.push_back("halt");
    running = false;
  }
  void stop_joint_pulses() override {
    events.push_back("pulses");
    running = false;
  }
  void decelerate_joints() override { events.push_back("decelerate"); }  // the joints keep running for a moment
  bool start_joint_move(const chessbot::JointMove&) override {
    running = true;
    return true;
  }
  bool joints_running() override { return running; }
  int32_t joint_steps_issued(uint8_t) override { return 0; }
  void drive_z(chessbot::ZDrive drive, uint8_t duty_percent) override {
    static const char* const names[] = {"coast", "raise", "lower", "brake"};
    events.push_back(std::string(names[static_cast<int>(drive)]) + ":" + std::to_string(duty_percent));
  }
  bool limit_actuated(chessbot::ZLimit limit) override { return limit == chessbot::ZLimit::kTop ? !bottom : bottom; }
  chessbot::I2cBus* i2c_bus() override { return provide_bus ? &chip : nullptr; }
  int count(const std::string& event) const {
    int n = 0;
    for (const std::string& e : events) n += e == event ? 1 : 0;
    return n;
  }
};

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

struct Bench {
  FakeSink sink;
  FakeHardware hardware;
  CommandProcessor processor;
  uint32_t now = 0;
  static FakeHardware& prepared(FakeHardware& hardware, bool provide_bus) {
    hardware.chip.healthy();
    hardware.provide_bus = provide_bus;
    return hardware;
  }
  explicit Bench(bool provide_bus = true, const SensorConfig& sensors = hand_sensors())
      : hardware(), processor(&sink, &prepared(hardware, provide_bus), chessbot::MotionConfig::from_project(),
                              chessbot::ZConfig::from_project(), chessbot::ServoConfig::from_project(), sensors,
                              chessbot::Ads1115Config::from_project()) {
    processor.poll_z(now);
    now += 20;
    processor.poll_z(now);  // Z reads TOP (the fake top switch is pressed)
  }
  void run(uint32_t ms) {
    for (uint32_t i = 0; i < ms; ++i) {
      ++now;
      processor.poll_sensors(now);
      processor.poll_z(now);
      processor.poll_motion();
    }
  }
  std::vector<std::string> send(const char* line) {
    sink.lines.clear();
    processor.handle_line(line, now);
    return sink.lines;
  }
  int alarms() const {
    int n = 0;
    for (const std::string& line : sink.lines) n += line == "!alarm:SENSOR_FAULT" ? 1 : 0;
    return n;
  }
};

bool contains(const std::vector<std::string>& lines, const std::string& needle) {
  for (const std::string& line : lines) {
    if (line.find(needle) != std::string::npos) return true;
  }
  return false;
}

}  // namespace

void test_pos_reports_the_averaged_sensor_angles_in_sa_and_sb() {
  Bench bench;
  bench.run(300);
  const std::vector<std::string> reply = bench.send("POS");
  TEST_ASSERT_EQUAL_INT(2, reply.size());
  TEST_ASSERT_TRUE(reply[0].find("SA=180 SB=90 ") != std::string::npos);  // alpha r = 0.5, beta r = 0.25
  TEST_ASSERT_TRUE(reply[0].find("A=0 B=0 ") != std::string::npos);       // the commanded angles are the steps' angles, not the sensors'
  TEST_ASSERT_EQUAL_STRING("ok", reply[1].c_str());
}

void test_pos_has_zero_sensor_angles_until_the_first_block_is_complete() {
  Bench bench;
  const std::vector<std::string> reply = bench.send("POS");
  TEST_ASSERT_TRUE(reply[0].find("SA=0 SB=0 ") != std::string::npos);
  bench.run(300);
  TEST_ASSERT_TRUE(bench.send("POS")[0].find("SA=180 SB=90 ") != std::string::npos);
}

void test_the_sensor_angles_use_k_and_b_of_each_sensor() {
  SensorConfig config = hand_sensors();
  config.k[chessbot::kJointAlpha] = -1.0;
  config.b_deg[chessbot::kJointAlpha] = 360.0;  // 180
  config.k[chessbot::kJointBeta] = 1.0;
  config.b_deg[chessbot::kJointBeta] = 10.0;    // 100
  Bench bench(true, config);
  bench.run(300);
  TEST_ASSERT_TRUE(bench.send("POS")[0].find("SA=180 SB=100 ") != std::string::npos);
}

void test_a_chip_that_stops_answering_stops_the_arm_in_a_controlled_way_and_sends_one_alarm() {
  Bench bench;
  bench.send("ENABLE");
  bench.run(200);
  bench.hardware.events.clear();
  bench.hardware.chip.present = false;
  int alarms = 0;
  for (int i = 0; i < 2000; ++i) {
    bench.sink.lines.clear();
    bench.run(1);
    alarms += bench.alarms();
  }
  TEST_ASSERT_EQUAL_INT(1, alarms);  // once, not repeated
  TEST_ASSERT_EQUAL_INT(1, bench.hardware.count("decelerate"));
  TEST_ASSERT_EQUAL_INT(0, bench.hardware.count("halt"));    // not the ESTOP stop
  TEST_ASSERT_EQUAL_INT(0, bench.hardware.count("pulses"));  // not the abrupt stop either
  TEST_ASSERT_EQUAL_INT(0, bench.hardware.count("drivers=0"));  // the drivers stay enabled
  TEST_ASSERT_EQUAL_INT(0, bench.hardware.count("drivers=1"));
  TEST_ASSERT_TRUE(bench.processor.state().drivers_enabled());
  TEST_ASSERT_TRUE(bench.processor.state().alarm_latched(protocol::AlarmCode::kSENSOR_FAULT));
  TEST_ASSERT_TRUE(!bench.processor.state().estop());  // a SENSOR_FAULT is not an ESTOP
}

void test_the_fault_comes_no_sooner_than_no_answer_ms() {
  Bench bench;
  bench.run(200);
  bench.hardware.chip.present = false;
  bench.sink.lines.clear();
  bench.run(chessbot::config::kSensorNoAnswerMs > 600 ? 1 : 400);  // the project value is 500 ms: nothing within 400
  TEST_ASSERT_EQUAL_INT(0, bench.alarms());
  TEST_ASSERT_TRUE(bench.sink.lines.empty());
}

void test_a_fault_makes_homing_mandatory_and_a_move_is_error_4() {
  Bench bench;
  chessbot::CommandProcessorTestPeer::set_homed(bench.processor);
  bench.run(200);
  TEST_ASSERT_TRUE(bench.processor.state().homed());
  bench.hardware.chip.volts[kAlpha] = 0.0;  // r = 0: out of range
  bench.run(200);
  TEST_ASSERT_TRUE(bench.processor.state().alarm_latched(protocol::AlarmCode::kSENSOR_FAULT));
  TEST_ASSERT_TRUE(!bench.processor.state().homed());
  const std::vector<std::string> reply = bench.send("MOVE A=90 B=45 F=20");
  TEST_ASSERT_EQUAL_INT(1, reply.size());
  TEST_ASSERT_EQUAL_STRING("error:4", reply[0].c_str());
}

void test_a_fault_clears_the_queue_and_a_pending_wait_gets_no_done() {
  Bench bench;
  chessbot::CommandProcessorTestPeer::set_homed(bench.processor);
  bench.send("ENABLE");
  bench.run(200);
  TEST_ASSERT_EQUAL_STRING("ok", bench.send("MOVE A=90 B=45 F=20")[0].c_str());
  TEST_ASSERT_EQUAL_STRING("ok", bench.send("MOVE A=100 B=45 F=20")[0].c_str());
  TEST_ASSERT_EQUAL_STRING("ok", bench.send("WAIT")[0].c_str());
  bench.run(1);
  TEST_ASSERT_TRUE(bench.hardware.running);
  bench.hardware.chip.volts[kVdd] = 1.0;  // the supply collapsed
  bench.sink.lines.clear();
  bench.run(300);
  TEST_ASSERT_TRUE(contains(bench.sink.lines, "!alarm:SENSOR_FAULT"));
  TEST_ASSERT_TRUE(bench.processor.queue().empty());
  bench.hardware.running = false;  // the joints came to rest
  bench.sink.lines.clear();
  bench.run(50);
  TEST_ASSERT_TRUE(!contains(bench.sink.lines, "done"));  // the WAIT was cancelled with the queue
}

void test_a_fault_brakes_a_z_move_and_cancels_its_done() {
  Bench bench;
  bench.run(200);
  TEST_ASSERT_EQUAL_STRING("ok", bench.send("ZDOWN")[0].c_str());
  bench.hardware.events.clear();
  bench.hardware.chip.present = false;
  bench.sink.lines.clear();
  bench.run(700);
  TEST_ASSERT_TRUE(contains(bench.sink.lines, "!alarm:SENSOR_FAULT"));
  TEST_ASSERT_EQUAL_INT(1, bench.hardware.count("brake:100"));
  TEST_ASSERT_TRUE(!contains(bench.sink.lines, "done"));
}

void test_reset_acknowledges_the_fault_and_the_sensors_come_back() {
  Bench bench;
  bench.run(200);
  bench.hardware.chip.present = false;
  bench.run(700);
  TEST_ASSERT_TRUE(bench.processor.state().alarm_latched(protocol::AlarmCode::kSENSOR_FAULT));
  TEST_ASSERT_TRUE(bench.send("POS")[0].find("SA=0 SB=0 ") != std::string::npos);  // no reading while faulty
  bench.hardware.chip.healthy();
  TEST_ASSERT_EQUAL_STRING("ok", bench.send("RESET")[0].c_str());
  TEST_ASSERT_TRUE(!bench.processor.state().alarm_latched(protocol::AlarmCode::kSENSOR_FAULT));
  bench.sink.lines.clear();
  bench.run(700);
  TEST_ASSERT_EQUAL_INT(0, bench.alarms());
  TEST_ASSERT_TRUE(bench.send("POS")[0].find("SA=180 SB=90 ") != std::string::npos);
}

void test_a_fault_that_is_still_there_after_reset_is_reported_again_once() {
  Bench bench;
  bench.run(200);
  bench.hardware.chip.present = false;
  bench.run(700);
  bench.send("RESET");
  int alarms = 0;
  for (int i = 0; i < 2000; ++i) {
    bench.sink.lines.clear();
    bench.run(1);
    alarms += bench.alarms();
  }
  TEST_ASSERT_EQUAL_INT(1, alarms);
}

void test_every_alarm_makes_homing_mandatory() {
  // SPEC 5.3: after any alarm homing is mandatory. SENSOR_FAULT is checked above; the others, once each, here.
  const protocol::AlarmCode alarms[] = {protocol::AlarmCode::kESTOP, protocol::AlarmCode::kLIMIT_Z, protocol::AlarmCode::kZ_TIMEOUT,
                                        protocol::AlarmCode::kSENSOR_FAULT, protocol::AlarmCode::kSTEP_LOSS, protocol::AlarmCode::kHB_TIMEOUT};
  for (protocol::AlarmCode alarm : alarms) {
    chessbot::DeviceState state;
    state.set_homed_z(true);
    state.set_homed_joints(true);
    if (alarm == protocol::AlarmCode::kESTOP) state.enter_estop();
    else if (alarm == protocol::AlarmCode::kLIMIT_Z) state.trip(alarm);
    else if (alarm == protocol::AlarmCode::kHB_TIMEOUT) state.enter_heartbeat_timeout();
    else state.raise_alarm(alarm);
    TEST_ASSERT_TRUE(!state.homed());
    TEST_ASSERT_TRUE(!state.homed_z() && !state.homed_joints());
    TEST_ASSERT_TRUE(state.alarm_latched(alarm));
  }
}

void test_without_a_bus_the_sensors_are_off_and_there_is_never_a_fault() {
  Bench bench(false);
  bench.run(3000);
  TEST_ASSERT_TRUE(bench.sink.lines.empty());
  TEST_ASSERT_TRUE(!bench.processor.state().any_alarm());
  TEST_ASSERT_TRUE(bench.send("POS")[0].find("SA=0 SB=0 ") != std::string::npos);
}

void test_with_the_sensors_disabled_in_settings_there_is_never_a_fault() {
  SensorConfig config = hand_sensors();
  config.enabled = false;
  Bench bench(true, config);
  bench.hardware.chip.present = false;
  bench.run(3000);
  TEST_ASSERT_TRUE(bench.sink.lines.empty());
  TEST_ASSERT_TRUE(!bench.processor.state().any_alarm());
}

void test_a_sensor_fault_in_an_estop_is_still_reported_and_keeps_the_estop() {
  Bench bench;
  bench.run(200);
  bench.send("ESTOP");
  bench.hardware.chip.present = false;
  bench.sink.lines.clear();
  bench.run(700);
  TEST_ASSERT_TRUE(contains(bench.sink.lines, "!alarm:SENSOR_FAULT"));
  TEST_ASSERT_TRUE(bench.processor.state().estop());  // RESET is still needed
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_pos_reports_the_averaged_sensor_angles_in_sa_and_sb);
  RUN_TEST(test_pos_has_zero_sensor_angles_until_the_first_block_is_complete);
  RUN_TEST(test_the_sensor_angles_use_k_and_b_of_each_sensor);
  RUN_TEST(test_a_chip_that_stops_answering_stops_the_arm_in_a_controlled_way_and_sends_one_alarm);
  RUN_TEST(test_the_fault_comes_no_sooner_than_no_answer_ms);
  RUN_TEST(test_a_fault_makes_homing_mandatory_and_a_move_is_error_4);
  RUN_TEST(test_a_fault_clears_the_queue_and_a_pending_wait_gets_no_done);
  RUN_TEST(test_a_fault_brakes_a_z_move_and_cancels_its_done);
  RUN_TEST(test_reset_acknowledges_the_fault_and_the_sensors_come_back);
  RUN_TEST(test_a_fault_that_is_still_there_after_reset_is_reported_again_once);
  RUN_TEST(test_every_alarm_makes_homing_mandatory);
  RUN_TEST(test_without_a_bus_the_sensors_are_off_and_there_is_never_a_fault);
  RUN_TEST(test_with_the_sensors_disabled_in_settings_there_is_never_a_fault);
  RUN_TEST(test_a_sensor_fault_in_an_estop_is_still_reported_and_keeps_the_estop);
  return UNITY_END();
}

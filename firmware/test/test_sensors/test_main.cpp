// Stage 4b-3, S4: the sensor scanner (docs/SPEC.md 4.3): the channel order, one register access per step, the conversion wait,
// r = V_OUT / V_A2, theta = k * r * 360 + b, block averaging, and the three faults. A fake ADS1115 converts at once; every
// expected number is typed out here.
#include <string>
#include <unity.h>
#include <vector>

#include "ads1115.h"
#include "config.h"
#include "sensors.h"

using chessbot::Ads1115Config;
using chessbot::I2cBus;
using chessbot::SensorConfig;
using chessbot::SensorFault;
using chessbot::SensorScanner;

void setUp(void) {}
void tearDown(void) {}

namespace {

// ADS1115 channels as wired in the project: A0 = beta, A1 = alpha, A2 = Vdd.
constexpr uint8_t kBeta = 0;
constexpr uint8_t kAlpha = 1;
constexpr uint8_t kVdd = 2;

struct FakeChip : I2cBus {
  double volts[4] = {0.0, 0.0, 0.0, 0.0};
  bool present = true;
  bool never_ready = false;
  uint16_t config = 0x8583;
  uint16_t conversion = 0;
  std::vector<uint16_t> started;  // the config word of every conversion that was started, in order
  uint32_t accesses = 0;
  bool write_register(uint8_t, uint8_t reg, uint16_t value) override {
    ++accesses;
    if (!present) return false;
    if (reg == 1) {
      started.push_back(value);
      const int channel = ((value >> 12) & 7) - 4;
      const double raw = volts[channel] / 4.096 * 32768.0;
      conversion = static_cast<uint16_t>(static_cast<int16_t>(raw + (raw >= 0 ? 0.5 : -0.5)));
      config = never_ready ? static_cast<uint16_t>(value & 0x7FFF) : static_cast<uint16_t>(value | 0x8000);
    }
    return true;
  }
  bool read_register(uint8_t, uint8_t reg, uint16_t* value) override {
    ++accesses;
    if (!present) return false;
    *value = reg == 0 ? conversion : config;
    return true;
  }
  void healthy() {
    volts[kVdd] = 3.3;
    volts[kAlpha] = 1.65;   // r = 0.5
    volts[kBeta] = 0.825;   // r = 0.25
  }
};

Ads1115Config ads_config() {
  Ads1115Config config;
  config.address = 0x48;
  config.pga_full_scale_v = 4.096;
  config.data_rate_sps = 128;
  return config;
}

SensorConfig sensor_config() {
  SensorConfig config;
  config.enabled = true;
  config.alpha_channel = kAlpha;
  config.beta_channel = kBeta;
  config.vdd_channel = kVdd;
  config.r_min = 0.02;
  config.r_max = 0.98;
  config.vdd_min_v = 2.5;
  config.average_samples = 4;
  config.no_answer_ms = 500;
  config.data_rate_sps = 128;
  config.k[chessbot::kJointAlpha] = 1.0;
  config.k[chessbot::kJointBeta] = 1.0;
  config.b_deg[chessbot::kJointAlpha] = 0.0;
  config.b_deg[chessbot::kJointBeta] = 0.0;
  return config;
}

// Step once per millisecond until ``now`` has advanced by ``ms``.
void run(SensorScanner& scanner, uint32_t& now, uint32_t ms) {
  for (uint32_t i = 0; i < ms; ++i) scanner.step(now++);
}

}  // namespace

void test_the_conversions_are_started_in_the_order_alpha_beta_vdd_and_repeat() {
  FakeChip chip;
  chip.healthy();
  SensorScanner scanner(&chip, sensor_config(), ads_config());
  uint32_t now = 0;
  run(scanner, now, 150);
  TEST_ASSERT_TRUE(chip.started.size() >= 6);
  // 4.096 V, 128 SPS: channel 1 (alpha) 0xD383, channel 0 (beta) 0xC383, channel 2 (Vdd) 0xE383, then the same again
  const uint16_t expected[] = {0xD383, 0xC383, 0xE383, 0xD383, 0xC383, 0xE383};
  for (size_t i = 0; i < 6; ++i) TEST_ASSERT_EQUAL_UINT16(expected[i], chip.started[i]);
}

void test_one_register_access_per_step_and_none_while_a_conversion_runs() {
  FakeChip chip;
  chip.healthy();
  SensorScanner scanner(&chip, sensor_config(), ads_config());
  uint32_t previous = 0;
  uint32_t quiet_steps = 0;
  for (uint32_t now = 0; now < 300; ++now) {
    scanner.step(now);
    TEST_ASSERT_TRUE(chip.accesses - previous <= 1);
    if (chip.accesses == previous) ++quiet_steps;
    previous = chip.accesses;
  }
  TEST_ASSERT_TRUE(quiet_steps > 100);  // the conversion time (8 ms at 128 SPS) is waited out, not polled in a tight loop
}

void test_the_first_poll_comes_only_after_the_conversion_time() {
  FakeChip chip;
  chip.healthy();
  SensorScanner scanner(&chip, sensor_config(), ads_config());
  scanner.step(100);  // starts the first conversion at t = 100
  TEST_ASSERT_EQUAL_UINT32(1, chip.accesses);
  for (uint32_t now = 101; now < 108; ++now) {  // 8 ms conversion time: nothing before t = 108
    scanner.step(now);
    TEST_ASSERT_EQUAL_UINT32(1, chip.accesses);
  }
  scanner.step(108);  // the wait is over
  scanner.step(109);  // poll
  TEST_ASSERT_EQUAL_UINT32(2, chip.accesses);
}

void test_the_angle_is_k_times_r_times_360_plus_b_averaged_over_a_block_of_scans() {
  FakeChip chip;
  chip.healthy();
  SensorScanner scanner(&chip, sensor_config(), ads_config());  // k = 1, b = 0, 4 scans per reading
  uint32_t now = 0;
  while (scanner.completed_scans() < 3) scanner.step(now++);
  TEST_ASSERT_TRUE(!scanner.has_reading());  // a reading needs the whole block
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, scanner.angle_deg(chessbot::kJointAlpha));
  while (scanner.completed_scans() < 4) scanner.step(now++);
  TEST_ASSERT_TRUE(scanner.has_reading());
  TEST_ASSERT_DOUBLE_WITHIN(0.001, 180.0, scanner.angle_deg(chessbot::kJointAlpha));  // r = 0.5
  TEST_ASSERT_DOUBLE_WITHIN(0.001, 90.0, scanner.angle_deg(chessbot::kJointBeta));    // r = 0.25
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.5, scanner.r(chessbot::kJointAlpha));
  TEST_ASSERT_EQUAL_INT(kBeta, sensor_config().beta_channel);
}

void test_k_and_b_are_per_sensor() {
  FakeChip chip;
  chip.healthy();
  SensorConfig config = sensor_config();
  config.k[chessbot::kJointAlpha] = -1.0;
  config.b_deg[chessbot::kJointAlpha] = 360.0;  // -1 * 0.5 * 360 + 360 = 180
  config.k[chessbot::kJointBeta] = 2.0;
  config.b_deg[chessbot::kJointBeta] = 10.0;    // 2 * 0.25 * 360 + 10 = 190
  SensorScanner scanner(&chip, config, ads_config());
  uint32_t now = 0;
  while (!scanner.has_reading()) scanner.step(now++);
  TEST_ASSERT_DOUBLE_WITHIN(0.001, 180.0, scanner.angle_deg(chessbot::kJointAlpha));
  TEST_ASSERT_DOUBLE_WITHIN(0.001, 190.0, scanner.angle_deg(chessbot::kJointBeta));
}

void test_the_helper_formula() {
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 180.0, chessbot::sensor_angle_deg(1.0, 0.5, 0.0));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 100.0, chessbot::sensor_angle_deg(1.0, 0.25, 10.0));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, -80.0, chessbot::sensor_angle_deg(-1.0, 0.25, 10.0));
}

void test_a_block_is_averaged_not_filtered_and_published_once_per_block() {
  FakeChip chip;
  chip.healthy();
  SensorConfig config = sensor_config();
  config.average_samples = 2;
  SensorScanner scanner(&chip, config, ads_config());
  uint32_t now = 0;
  chip.volts[kAlpha] = 1.32;  // r = 0.4
  while (scanner.completed_scans() < 1) scanner.step(now++);
  chip.volts[kAlpha] = 1.98;  // r = 0.6
  while (scanner.completed_scans() < 2) scanner.step(now++);
  TEST_ASSERT_TRUE(scanner.has_reading());
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 180.0, scanner.angle_deg(chessbot::kJointAlpha));  // mean of 144 and 216
  chip.volts[kAlpha] = 0.99;  // r = 0.3
  while (scanner.completed_scans() < 3) scanner.step(now++);
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 180.0, scanner.angle_deg(chessbot::kJointAlpha));  // unchanged until the next block is full
  chip.volts[kAlpha] = 0.99;
  while (scanner.completed_scans() < 4) scanner.step(now++);
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 108.0, scanner.angle_deg(chessbot::kJointAlpha));  // r = 0.3 twice
}

void test_r_outside_the_limits_is_a_range_fault_and_r_inside_is_fine() {
  struct Case {
    double alpha_volts;
    bool fault;
  };
  // Vdd = 3.3 V: r = 0.0152 and r = 0.99 are outside 0.02 .. 0.98; r = 0.03 and r = 0.97 are inside
  const Case cases[] = {{0.05, true}, {3.267, true}, {0.0, true}, {0.099, false}, {3.201, false}};
  for (const Case& c : cases) {
    FakeChip chip;
    chip.healthy();
    chip.volts[kAlpha] = c.alpha_volts;
    SensorScanner scanner(&chip, sensor_config(), ads_config());
    uint32_t now = 0;
    run(scanner, now, 400);
    TEST_ASSERT_TRUE((scanner.fault() == SensorFault::kRange) == c.fault);
    TEST_ASSERT_TRUE(scanner.has_reading() != c.fault);
  }
}

void test_the_beta_sensor_is_checked_too() {
  FakeChip chip;
  chip.healthy();
  chip.volts[kBeta] = 3.3;  // r = 1
  SensorScanner scanner(&chip, sensor_config(), ads_config());
  uint32_t now = 0;
  run(scanner, now, 200);
  TEST_ASSERT_TRUE(scanner.fault() == SensorFault::kRange);
}

void test_a_low_vdd_is_a_vdd_fault_and_never_divides_by_it() {
  FakeChip chip;
  chip.healthy();
  chip.volts[kVdd] = 2.0;
  SensorScanner scanner(&chip, sensor_config(), ads_config());
  uint32_t now = 0;
  run(scanner, now, 200);
  TEST_ASSERT_TRUE(scanner.fault() == SensorFault::kVdd);
  chip.volts[kVdd] = 0.0;
  SensorScanner zero(&chip, sensor_config(), ads_config());
  now = 0;
  run(zero, now, 200);
  TEST_ASSERT_TRUE(zero.fault() == SensorFault::kVdd);
}

void test_a_chip_that_stops_answering_is_a_fault_after_exactly_no_answer_ms() {
  FakeChip chip;
  chip.healthy();
  SensorScanner scanner(&chip, sensor_config(), ads_config());
  uint32_t now = 0;
  run(scanner, now, 300);
  TEST_ASSERT_TRUE(scanner.fault() == SensorFault::kNone && scanner.has_reading());
  // The last conversion completed at some t0 <= now; unplug the chip and count from there.
  chip.present = false;
  uint32_t faulted_at = 0;
  while (scanner.fault() == SensorFault::kNone && now < 3000) {
    scanner.step(now);
    if (scanner.fault() != SensorFault::kNone) faulted_at = now;
    ++now;
  }
  TEST_ASSERT_TRUE(scanner.fault() == SensorFault::kNoAnswer);
  TEST_ASSERT_TRUE(faulted_at >= 300 + 500 - 30);  // no earlier than no_answer_ms after the last completed conversion...
  TEST_ASSERT_TRUE(faulted_at <= 300 + 500);       // ...and no later than no_answer_ms after the unplugging
  TEST_ASSERT_TRUE(!scanner.has_reading());
}

void test_a_chip_that_never_finishes_a_conversion_is_a_no_answer_fault() {
  FakeChip chip;
  chip.healthy();
  chip.never_ready = true;
  SensorScanner scanner(&chip, sensor_config(), ads_config());
  uint32_t now = 0;
  run(scanner, now, 499);
  TEST_ASSERT_TRUE(scanner.fault() == SensorFault::kNone);
  run(scanner, now, 5);
  TEST_ASSERT_TRUE(scanner.fault() == SensorFault::kNoAnswer);
}

void test_a_chip_that_is_missing_at_boot_is_a_fault_too() {
  FakeChip chip;
  chip.present = false;
  SensorScanner scanner(&chip, sensor_config(), ads_config());
  uint32_t now = 1000;
  run(scanner, now, 499);
  TEST_ASSERT_TRUE(scanner.fault() == SensorFault::kNone);  // the timer starts at the first step, not at power-up
  run(scanner, now, 5);
  TEST_ASSERT_TRUE(scanner.fault() == SensorFault::kNoAnswer);
}

void test_a_dead_bus_is_not_hammered_every_step() {
  FakeChip chip;
  chip.present = false;
  SensorScanner scanner(&chip, sensor_config(), ads_config());
  uint32_t now = 0;
  uint32_t previous = 0;
  for (uint32_t i = 0; i < 100; ++i) {
    scanner.step(now++);
    TEST_ASSERT_TRUE(chip.accesses - previous <= 1);
    previous = chip.accesses;
  }
  TEST_ASSERT_TRUE(chip.accesses <= 100);
}

void test_after_a_fault_the_scanner_is_quiet_until_restart() {
  FakeChip chip;
  chip.healthy();
  chip.volts[kAlpha] = 0.0;
  SensorScanner scanner(&chip, sensor_config(), ads_config());
  uint32_t now = 0;
  run(scanner, now, 200);
  TEST_ASSERT_TRUE(scanner.fault() == SensorFault::kRange);
  const uint32_t accesses = chip.accesses;
  run(scanner, now, 200);
  TEST_ASSERT_EQUAL_UINT32(accesses, chip.accesses);  // no bus traffic, the fault is sticky
  TEST_ASSERT_TRUE(scanner.fault() == SensorFault::kRange);
  chip.healthy();
  scanner.restart(now);
  TEST_ASSERT_TRUE(scanner.fault() == SensorFault::kNone && !scanner.has_reading());
  run(scanner, now, 300);
  TEST_ASSERT_TRUE(scanner.fault() == SensorFault::kNone && scanner.has_reading());
  TEST_ASSERT_DOUBLE_WITHIN(0.001, 180.0, scanner.angle_deg(chessbot::kJointAlpha));
}

void test_a_fault_drops_the_partial_block_and_the_published_reading() {
  FakeChip chip;
  chip.healthy();
  SensorScanner scanner(&chip, sensor_config(), ads_config());
  uint32_t now = 0;
  while (!scanner.has_reading()) scanner.step(now++);
  chip.volts[kAlpha] = 0.0;
  run(scanner, now, 200);
  TEST_ASSERT_TRUE(!scanner.has_reading());
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, scanner.angle_deg(chessbot::kJointAlpha));
}

void test_a_disabled_scanner_or_one_without_a_bus_never_touches_anything() {
  FakeChip chip;
  SensorConfig config = sensor_config();
  config.enabled = false;
  SensorScanner disabled(&chip, config, ads_config());
  SensorScanner no_bus(nullptr, sensor_config(), ads_config());
  uint32_t now = 0;
  run(disabled, now, 2000);
  run(no_bus, now, 2000);
  TEST_ASSERT_TRUE(!disabled.enabled() && !no_bus.enabled());
  TEST_ASSERT_EQUAL_UINT32(0, chip.accesses);
  TEST_ASSERT_TRUE(disabled.fault() == SensorFault::kNone && no_bus.fault() == SensorFault::kNone);  // no fault without sensors
}

void test_the_millisecond_counter_may_wrap() {
  FakeChip chip;
  chip.healthy();
  SensorScanner scanner(&chip, sensor_config(), ads_config());
  uint32_t now = 0xFFFFFF00u;  // 256 ms before the wrap
  run(scanner, now, 600);       // crosses the wrap
  TEST_ASSERT_TRUE(scanner.fault() == SensorFault::kNone);
  TEST_ASSERT_TRUE(scanner.has_reading());
}

void test_the_project_config_matches_settings() {
  const SensorConfig config = SensorConfig::from_project();
  TEST_ASSERT_EQUAL_INT(chessbot::config::kAdcChannelAlpha, config.alpha_channel);
  TEST_ASSERT_EQUAL_INT(chessbot::config::kAdcChannelBeta, config.beta_channel);
  TEST_ASSERT_EQUAL_INT(chessbot::config::kAdcChannelVdd, config.vdd_channel);
  TEST_ASSERT_TRUE(config.average_samples >= 1);
  TEST_ASSERT_TRUE(config.r_min < config.r_max);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_the_conversions_are_started_in_the_order_alpha_beta_vdd_and_repeat);
  RUN_TEST(test_one_register_access_per_step_and_none_while_a_conversion_runs);
  RUN_TEST(test_the_first_poll_comes_only_after_the_conversion_time);
  RUN_TEST(test_the_angle_is_k_times_r_times_360_plus_b_averaged_over_a_block_of_scans);
  RUN_TEST(test_k_and_b_are_per_sensor);
  RUN_TEST(test_the_helper_formula);
  RUN_TEST(test_a_block_is_averaged_not_filtered_and_published_once_per_block);
  RUN_TEST(test_r_outside_the_limits_is_a_range_fault_and_r_inside_is_fine);
  RUN_TEST(test_the_beta_sensor_is_checked_too);
  RUN_TEST(test_a_low_vdd_is_a_vdd_fault_and_never_divides_by_it);
  RUN_TEST(test_a_chip_that_stops_answering_is_a_fault_after_exactly_no_answer_ms);
  RUN_TEST(test_a_chip_that_never_finishes_a_conversion_is_a_no_answer_fault);
  RUN_TEST(test_a_chip_that_is_missing_at_boot_is_a_fault_too);
  RUN_TEST(test_a_dead_bus_is_not_hammered_every_step);
  RUN_TEST(test_after_a_fault_the_scanner_is_quiet_until_restart);
  RUN_TEST(test_a_fault_drops_the_partial_block_and_the_published_reading);
  RUN_TEST(test_a_disabled_scanner_or_one_without_a_bus_never_touches_anything);
  RUN_TEST(test_the_millisecond_counter_may_wrap);
  RUN_TEST(test_the_project_config_matches_settings);
  return UNITY_END();
}

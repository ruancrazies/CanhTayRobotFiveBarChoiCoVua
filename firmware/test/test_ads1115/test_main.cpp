// Stage 4b-3, S4: the ADS1115 register driver (docs/SPEC.md 4.3). The expected config words are typed out from the data sheet
// (Register Map, "Config register"), NOT computed with the code under test:
//   OS bit15 | MUX bits14:12 (100 + channel) | PGA bits11:9 | MODE bit8 (1) | DR bits7:5 | COMP_QUE bits1:0 (11)
// 4.096 V = PGA 001, 128 SPS = DR 100:  channel 0 = 1 100 001 1 100 00011 = 0xC383, channel 1 = 0xD383, 2 = 0xE383, 3 = 0xF383.
#include <string>
#include <unity.h>
#include <vector>

#include "ads1115.h"
#include "config.h"

using chessbot::Ads1115;
using chessbot::Ads1115Config;
using chessbot::I2cBus;

void setUp(void) {}
void tearDown(void) {}

namespace {

struct FakeBus : I2cBus {
  struct Access {
    bool is_write;
    uint8_t address;
    uint8_t reg;
    uint16_t value;
  };
  std::vector<Access> accesses;
  bool fail = false;
  uint16_t config_register = 0x8583;  // power-up value, OS = 1
  uint16_t conversion_register = 0;
  bool write_register(uint8_t address, uint8_t reg, uint16_t value) override {
    accesses.push_back({true, address, reg, value});
    return !fail;
  }
  bool read_register(uint8_t address, uint8_t reg, uint16_t* value) override {
    accesses.push_back({false, address, reg, 0});
    if (fail) return false;
    *value = reg == 0 ? conversion_register : config_register;
    return true;
  }
};

Ads1115Config hand_config() {
  Ads1115Config config;
  config.address = 0x48;
  config.pga_full_scale_v = 4.096;
  config.data_rate_sps = 128;
  return config;
}

}  // namespace

void test_the_config_word_of_each_channel_at_4096_mv_and_128_sps() {
  uint16_t packed = 0;
  TEST_ASSERT_TRUE(chessbot::ads1115::config_word(hand_config(), 0, &packed));
  TEST_ASSERT_EQUAL_UINT16(0xC383, packed);
  TEST_ASSERT_TRUE(chessbot::ads1115::config_word(hand_config(), 1, &packed));
  TEST_ASSERT_EQUAL_UINT16(0xD383, packed);
  TEST_ASSERT_TRUE(chessbot::ads1115::config_word(hand_config(), 2, &packed));
  TEST_ASSERT_EQUAL_UINT16(0xE383, packed);
  TEST_ASSERT_TRUE(chessbot::ads1115::config_word(hand_config(), 3, &packed));
  TEST_ASSERT_EQUAL_UINT16(0xF383, packed);
}

void test_the_config_word_follows_the_pga_and_the_data_rate() {
  Ads1115Config config = hand_config();
  config.pga_full_scale_v = 6.144;  // PGA 000
  config.data_rate_sps = 8;         // DR 000: 1 100 000 1 000 00011
  uint16_t packed = 0;
  TEST_ASSERT_TRUE(chessbot::ads1115::config_word(config, 0, &packed));
  TEST_ASSERT_EQUAL_UINT16(0xC103, packed);
  config.pga_full_scale_v = 0.256;  // PGA 101
  config.data_rate_sps = 860;       // DR 111: 1 111 101 1 111 00011
  TEST_ASSERT_TRUE(chessbot::ads1115::config_word(config, 3, &packed));
  TEST_ASSERT_EQUAL_UINT16(0xFBE3, packed);
}

void test_every_pga_and_data_rate_code() {
  const double full_scale[] = {6.144, 4.096, 2.048, 1.024, 0.512, 0.256};
  for (uint8_t code = 0; code < 6; ++code) {
    uint8_t found = 99;
    TEST_ASSERT_TRUE(chessbot::ads1115::pga_code(full_scale[code], &found));
    TEST_ASSERT_EQUAL_UINT8(code, found);
  }
  const uint16_t rates[] = {8, 16, 32, 64, 128, 250, 475, 860};
  for (uint8_t code = 0; code < 8; ++code) {
    uint8_t found = 99;
    TEST_ASSERT_TRUE(chessbot::ads1115::rate_code(rates[code], &found));
    TEST_ASSERT_EQUAL_UINT8(code, found);
  }
}

void test_a_bad_channel_pga_or_rate_gives_no_config_word() {
  uint16_t packed = 0x1234;
  TEST_ASSERT_TRUE(!chessbot::ads1115::config_word(hand_config(), 4, &packed));
  Ads1115Config config = hand_config();
  config.pga_full_scale_v = 3.3;
  TEST_ASSERT_TRUE(!chessbot::ads1115::config_word(config, 0, &packed));
  config = hand_config();
  config.data_rate_sps = 100;
  TEST_ASSERT_TRUE(!chessbot::ads1115::config_word(config, 0, &packed));
  TEST_ASSERT_EQUAL_UINT16(0x1234, packed);  // untouched
}

void test_the_raw_value_is_signed_and_one_lsb_is_full_scale_over_32768() {
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, chessbot::ads1115::raw_to_volts(0, 4.096));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1.65, chessbot::ads1115::raw_to_volts(13200, 4.096));   // 13200 / 32768 * 4.096
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 3.3, chessbot::ads1115::raw_to_volts(26400, 4.096));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, -4.096, chessbot::ads1115::raw_to_volts(-32768, 4.096));
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 4.095875, chessbot::ads1115::raw_to_volts(32767, 4.096));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.125, chessbot::ads1115::raw_to_volts(1000, 4.096));  // 1 LSB = 125 uV
}

void test_the_conversion_time_is_one_period_of_the_data_rate_rounded_up() {
  TEST_ASSERT_EQUAL_UINT32(125, chessbot::ads1115::conversion_time_ms(8));
  TEST_ASSERT_EQUAL_UINT32(8, chessbot::ads1115::conversion_time_ms(128));  // 7.8 ms
  TEST_ASSERT_EQUAL_UINT32(4, chessbot::ads1115::conversion_time_ms(250));
  TEST_ASSERT_EQUAL_UINT32(3, chessbot::ads1115::conversion_time_ms(475));  // 2.1 ms
  TEST_ASSERT_EQUAL_UINT32(2, chessbot::ads1115::conversion_time_ms(860));  // 1.16 ms
  TEST_ASSERT_EQUAL_UINT32(0, chessbot::ads1115::conversion_time_ms(0));
}

void test_a_word_is_sent_most_significant_byte_first() {
  TEST_ASSERT_EQUAL_UINT8(0xC3, chessbot::ads1115::word_high_byte(0xC383));
  TEST_ASSERT_EQUAL_UINT8(0x83, chessbot::ads1115::word_low_byte(0xC383));
  TEST_ASSERT_EQUAL_UINT16(0xC383, chessbot::ads1115::make_word(0xC3, 0x83));
  TEST_ASSERT_EQUAL_UINT16(0x00FF, chessbot::ads1115::make_word(0x00, 0xFF));
}

void test_start_writes_the_config_register_of_the_channel_with_one_access() {
  FakeBus bus;
  Ads1115 ads(&bus, hand_config());
  TEST_ASSERT_TRUE(ads.start(1));
  TEST_ASSERT_EQUAL_INT(1, bus.accesses.size());
  TEST_ASSERT_TRUE(bus.accesses[0].is_write);
  TEST_ASSERT_EQUAL_UINT8(0x48, bus.accesses[0].address);
  TEST_ASSERT_EQUAL_UINT8(1, bus.accesses[0].reg);
  TEST_ASSERT_EQUAL_UINT16(0xD383, bus.accesses[0].value);
  bus.fail = true;
  TEST_ASSERT_TRUE(!ads.start(1));
  bus.accesses.clear();
  bus.fail = false;
  TEST_ASSERT_TRUE(!ads.start(4));  // a bad channel never reaches the bus
  TEST_ASSERT_TRUE(bus.accesses.empty());
}

void test_poll_reads_the_os_bit_of_the_config_register() {
  FakeBus bus;
  Ads1115 ads(&bus, hand_config());
  bus.config_register = 0x4383;  // OS = 0: still converting
  TEST_ASSERT_TRUE(ads.poll() == Ads1115::Poll::kBusy);
  bus.config_register = 0xC383;  // OS = 1: done
  TEST_ASSERT_TRUE(ads.poll() == Ads1115::Poll::kReady);
  bus.fail = true;
  TEST_ASSERT_TRUE(ads.poll() == Ads1115::Poll::kError);
  TEST_ASSERT_EQUAL_INT(3, bus.accesses.size());
  TEST_ASSERT_TRUE(!bus.accesses[0].is_write && bus.accesses[0].reg == 1);
}

void test_read_volts_reads_the_conversion_register_and_scales_by_the_pga() {
  FakeBus bus;
  Ads1115 ads(&bus, hand_config());
  bus.conversion_register = 13200;
  double volts = 0;
  TEST_ASSERT_TRUE(ads.read_volts(&volts));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1.65, volts);
  TEST_ASSERT_EQUAL_INT(1, bus.accesses.size());
  TEST_ASSERT_TRUE(!bus.accesses[0].is_write && bus.accesses[0].reg == 0);
  bus.conversion_register = static_cast<uint16_t>(-8000);  // a negative result (two's complement)
  TEST_ASSERT_TRUE(ads.read_volts(&volts));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, -1.0, volts);
  bus.fail = true;
  volts = 7.0;
  TEST_ASSERT_TRUE(!ads.read_volts(&volts));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 7.0, volts);  // untouched
}

void test_the_project_config_is_a_valid_ads1115_setup() {
  const Ads1115Config config = Ads1115Config::from_project();
  uint16_t packed = 0;
  for (uint8_t channel = 0; channel < 4; ++channel) {
    TEST_ASSERT_TRUE(chessbot::ads1115::config_word(config, channel, &packed));
  }
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_the_config_word_of_each_channel_at_4096_mv_and_128_sps);
  RUN_TEST(test_the_config_word_follows_the_pga_and_the_data_rate);
  RUN_TEST(test_every_pga_and_data_rate_code);
  RUN_TEST(test_a_bad_channel_pga_or_rate_gives_no_config_word);
  RUN_TEST(test_the_raw_value_is_signed_and_one_lsb_is_full_scale_over_32768);
  RUN_TEST(test_the_conversion_time_is_one_period_of_the_data_rate_rounded_up);
  RUN_TEST(test_a_word_is_sent_most_significant_byte_first);
  RUN_TEST(test_start_writes_the_config_register_of_the_channel_with_one_access);
  RUN_TEST(test_poll_reads_the_os_bit_of_the_config_register);
  RUN_TEST(test_read_volts_reads_the_conversion_register_and_scales_by_the_pga);
  RUN_TEST(test_the_project_config_is_a_valid_ads1115_setup);
  return UNITY_END();
}

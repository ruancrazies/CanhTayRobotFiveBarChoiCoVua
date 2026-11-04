#include "ads1115.h"

#include "project_headers.h"

namespace chessbot {

namespace {

// ADS1115 data sheet constants (chip facts, not settings).
constexpr uint8_t kOsBit = 15;           // config bit 15: OS
constexpr uint8_t kMuxShift = 12;        // config bits 14:12: MUX
constexpr uint8_t kMuxSingleEnded = 4;   // MUX 100 = AIN0 against GND; 101, 110, 111 = AIN1, AIN2, AIN3
constexpr uint8_t kChannelCount = 4;
constexpr uint8_t kByteBits = 8;
constexpr uint8_t kPgaShift = 9;         // config bits 11:9: PGA
constexpr uint8_t kModeBit = 8;          // config bit 8: MODE, 1 = single-shot
constexpr uint8_t kRateShift = 5;        // config bits 7:5: DR
constexpr uint8_t kComparatorOff = 3;    // config bits 1:0: COMP_QUE = 11 disables the comparator
constexpr double kRawFullScale = 32768.0;
constexpr uint32_t kMillisecondsPerSecond = 1000;

struct PgaEntry {
  double full_scale_v;
  uint8_t code;
};
constexpr PgaEntry kPga[] = {{6.144, 0}, {4.096, 1}, {2.048, 2}, {1.024, 3}, {0.512, 4}, {0.256, 5}};

struct RateEntry {
  uint16_t samples_per_second;
  uint8_t code;
};
constexpr RateEntry kRates[] = {{8, 0}, {16, 1}, {32, 2}, {64, 3}, {128, 4}, {250, 5}, {475, 6}, {860, 7}};

}  // namespace

Ads1115Config Ads1115Config::from_project() {
  Ads1115Config config;
  config.address = pins::kAds1115I2cAddress;
  config.pga_full_scale_v = config::kAds1115PgaFullScaleV;
  config.data_rate_sps = config::kAds1115DataRateSps;
  return config;
}

namespace ads1115 {

bool pga_code(double full_scale_v, uint8_t* code) {
  for (const PgaEntry& entry : kPga) {
    if (full_scale_v > entry.full_scale_v - 1e-6 && full_scale_v < entry.full_scale_v + 1e-6) {
      *code = entry.code;
      return true;
    }
  }
  return false;
}

bool rate_code(uint16_t samples_per_second, uint8_t* code) {
  for (const RateEntry& entry : kRates) {
    if (entry.samples_per_second == samples_per_second) {
      *code = entry.code;
      return true;
    }
  }
  return false;
}

bool config_word(const Ads1115Config& config, uint8_t channel, uint16_t* packed) {
  uint8_t pga = 0;
  uint8_t rate = 0;
  if (channel >= kChannelCount || !pga_code(config.pga_full_scale_v, &pga) || !rate_code(config.data_rate_sps, &rate)) {
    return false;
  }
  const uint32_t value = (1UL << kOsBit) | (static_cast<uint32_t>(kMuxSingleEnded + channel) << kMuxShift) |
                         (static_cast<uint32_t>(pga) << kPgaShift) | (1UL << kModeBit) | (static_cast<uint32_t>(rate) << kRateShift) |
                         kComparatorOff;
  *packed = static_cast<uint16_t>(value);
  return true;
}

uint8_t word_high_byte(uint16_t packed) { return static_cast<uint8_t>(packed >> kByteBits); }
uint8_t word_low_byte(uint16_t packed) { return static_cast<uint8_t>(packed); }
uint16_t make_word(uint8_t high, uint8_t low) { return static_cast<uint16_t>((static_cast<uint32_t>(high) << kByteBits) | low); }

double raw_to_volts(int16_t raw, double full_scale_v) { return static_cast<double>(raw) * full_scale_v / kRawFullScale; }

uint32_t conversion_time_ms(uint16_t samples_per_second) {
  if (samples_per_second == 0) {
    return 0;
  }
  return (kMillisecondsPerSecond + samples_per_second - 1) / samples_per_second;
}

}  // namespace ads1115

bool Ads1115::start(uint8_t channel) {
  uint16_t packed = 0;
  return ads1115::config_word(config_, channel, &packed) && bus_->write_register(config_.address, ads1115::kRegisterConfig, packed);
}

Ads1115::Poll Ads1115::poll() {
  uint16_t packed = 0;
  if (!bus_->read_register(config_.address, ads1115::kRegisterConfig, &packed)) {
    return Poll::kError;
  }
  return (packed & (1U << kOsBit)) != 0 ? Poll::kReady : Poll::kBusy;
}

bool Ads1115::read_volts(double* volts) {
  uint16_t packed = 0;
  if (!bus_->read_register(config_.address, ads1115::kRegisterConversion, &packed)) {
    return false;
  }
  *volts = ads1115::raw_to_volts(static_cast<int16_t>(packed), config_.pga_full_scale_v);
  return true;
}

}  // namespace chessbot

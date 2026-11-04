// A small register-level driver for the ADS1115 (16-bit I2C ADC), docs/SPEC.md section 4.3, with no hardware access of its
// own: the I2C transactions go through the I2cBus interface, which src/main.cpp implements on top of Wire. No extra library is
// used. Only single-ended, single-shot conversions are needed (A0..A3 against GND, comparator off).
//
// Every call below does ONE register access (a write, or a read: pointer write + two bytes) at most and never waits: the caller (SensorScanner) starts a conversion, comes
// back after the conversion time and polls, so the main loop is never blocked for a whole conversion.
//
// Register layout (ADS1115 data sheet, "Register Map"): pointer 0 = conversion result (signed 16 bit, 1 LSB = full scale /
// 32768), pointer 1 = config. Config bit 15 = OS (write 1: start a single conversion; read 1: not converting), bits 14:12 = MUX
// (100 + channel = AINx against GND), bits 11:9 = PGA, bit 8 = MODE (1 = single-shot), bits 7:5 = data rate, bits 1:0 = comparator
// queue (11 = comparator disabled).
#ifndef CHESSBOT_ADS1115_H
#define CHESSBOT_ADS1115_H

#include <stdint.h>

#include "project_headers.h"

namespace chessbot {

// What the driver needs from the board: one 16-bit register write and one 16-bit register read, each a single I2C
// register access. Both return false when the chip did not acknowledge (or the bus timed out).
class I2cBus {
 public:
  virtual ~I2cBus() {}
  virtual bool write_register(uint8_t address, uint8_t reg, uint16_t value) = 0;
  virtual bool read_register(uint8_t address, uint8_t reg, uint16_t* value) = 0;
};

struct Ads1115Config {
  uint8_t address;          // electrical.ads1115.address
  double pga_full_scale_v;  // electrical.ads1115.pga_full_scale_v
  uint16_t data_rate_sps;   // electrical.ads1115.data_rate_sps

  static Ads1115Config from_project();
};

namespace ads1115 {

constexpr uint8_t kRegisterConversion = 0;
constexpr uint8_t kRegisterConfig = 1;
constexpr uint8_t kRegisterBytes = 2;  // every ADS1115 register is 16 bits wide

// The PGA code (config bits 11:9) of a full scale in volts, and the data-rate code (bits 7:5) of a rate in samples per
// second. False when the value is not one the chip has.
bool pga_code(double full_scale_v, uint8_t* code);
bool rate_code(uint16_t samples_per_second, uint8_t* code);

// The config word that starts a single-shot conversion of single-ended ``channel`` (0..3). False for a bad channel, PGA or rate.
bool config_word(const Ads1115Config& config, uint8_t channel, uint16_t* packed);

// A 16-bit register is sent and received most significant byte first.
uint8_t word_high_byte(uint16_t packed);
uint8_t word_low_byte(uint16_t packed);
uint16_t make_word(uint8_t high, uint8_t low);

// The conversion result as volts: raw * full scale / 32768.
double raw_to_volts(int16_t raw, double full_scale_v);

// How long a conversion takes, rounded up to whole milliseconds (one period of the data rate).
uint32_t conversion_time_ms(uint16_t samples_per_second);

}  // namespace ads1115

// One ADS1115 on an I2cBus.
class Ads1115 {
 public:
  enum class Poll : uint8_t { kBusy, kReady, kError };

  Ads1115(I2cBus* bus, const Ads1115Config& config) : bus_(bus), config_(config) {}

  // Start a single-shot conversion of ``channel``: one register access. False when the chip did not answer or the arguments are bad.
  bool start(uint8_t channel);
  // Is the conversion finished? One register access (reads the config register, OS bit). kError: the chip did not answer.
  Poll poll();
  // Read the finished conversion in volts: one register access. False when the chip did not answer.
  bool read_volts(double* volts);

 private:
  I2cBus* bus_;
  Ads1115Config config_;
};

}  // namespace chessbot

#endif  // CHESSBOT_ADS1115_H

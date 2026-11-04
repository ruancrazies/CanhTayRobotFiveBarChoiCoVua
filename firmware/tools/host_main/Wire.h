// HOST-ONLY stand-in for Arduino-ESP32's Wire.h (class TwoWire, 2.0.x), with a fake ADS1115 behind it. Signatures are the real ones
// (libraries/Wire/src/Wire.h of arduino-esp32 2.0.17): begin(int sda, int scl, uint32_t frequency), setTimeOut(uint16_t),
// beginTransmission(uint8_t), write(uint8_t), endTransmission() -> 0 on success, requestFrom(uint8_t, uint8_t), read().
//
// The fake chip answers like the data sheet: a write of pointer + 2 bytes sets a register; a config write with OS = 1 converts the
// selected channel at once (the host has no conversion time: the core's own wait is what the tests advance); a write of only the
// pointer selects the register that the next requestFrom reads. ``host_wire::chip().present = false`` makes every transaction fail
// like an unplugged chip (endTransmission() returns 2, requestFrom() returns 0).
// Not part of any PlatformIO build.
#ifndef HOST_WIRE_STUB_H
#define HOST_WIRE_STUB_H

#include <deque>
#include <string>
#include <vector>

#include "Arduino.h"

namespace host_wire {
struct Chip {
  bool present = true;
  uint8_t address = 0x48;
  uint16_t config = 0x8583;  // the power-up value: OS = 1 (idle)
  uint16_t conversion = 0;
  double volts[4] = {0.0, 0.0, 0.0, 0.0};  // what each input pin sees
  double full_scale_v = 4.096;
  bool never_ready = false;  // the conversion never finishes: OS stays 0
  uint8_t pointer = 0;
};
inline Chip& chip() {
  static Chip c;
  return c;
}
inline uint32_t& transactions() {  // every endTransmission() and every requestFrom()
  static uint32_t n = 0;
  return n;
}
inline uint32_t& register_accesses() {  // one per register write or read: every endTransmission() (a read is a pointer write + requestFrom)
  static uint32_t n = 0;
  return n;
}
}  // namespace host_wire

class TwoWire {
 public:
  bool begin(int sda, int scl, uint32_t frequency = 0) {
    host_arduino::log().push_back("wire.begin " + std::to_string(sda) + " " + std::to_string(scl) + " " + std::to_string(frequency));
    return true;
  }
  void setTimeOut(uint16_t timeout_ms) { host_arduino::log().push_back("wire.timeout " + std::to_string(timeout_ms)); }
  bool setClock(uint32_t) { return true; }
  void beginTransmission(uint8_t address) {
    address_ = address;
    out_.clear();
  }
  size_t write(uint8_t value) {
    out_.push_back(value);
    return 1;
  }
  uint8_t endTransmission() {
    ++host_wire::transactions();
    ++host_wire::register_accesses();
    host_wire::Chip& chip = host_wire::chip();
    if (!chip.present || address_ != chip.address) return 2;
    if (!out_.empty()) chip.pointer = out_[0];
    if (out_.size() == 3) {
      const uint16_t value = static_cast<uint16_t>((out_[1] << 8) | out_[2]);
      if (chip.pointer == 1) {
        if ((value & 0x8000) != 0 && !chip.never_ready) {
          const int channel = ((value >> 12) & 0x7) - 4;
          const double scaled = chip.volts[channel] / chip.full_scale_v * 32768.0;
          const double raw = static_cast<double>(static_cast<long>(scaled + (scaled >= 0 ? 0.5 : -0.5)));  // (round() is an Arduino macro)
          const double clamped = raw > 32767.0 ? 32767.0 : (raw < -32768.0 ? -32768.0 : raw);
          chip.conversion = static_cast<uint16_t>(static_cast<int16_t>(clamped));
          chip.config = static_cast<uint16_t>(value | 0x8000);
        } else if ((value & 0x8000) != 0) {
          chip.config = static_cast<uint16_t>(value & 0x7FFF);  // started, never finishes
        } else {
          chip.config = value;
        }
      }
    }
    return 0;
  }
  uint8_t requestFrom(uint8_t address, uint8_t count) {
    ++host_wire::transactions();
    host_wire::Chip& chip = host_wire::chip();
    in_.clear();
    if (!chip.present || address != chip.address) return 0;
    const uint16_t register_value = chip.pointer == 0 ? chip.conversion : chip.config;
    if (count >= 1) in_.push_back(static_cast<int>(register_value >> 8));
    if (count >= 2) in_.push_back(static_cast<int>(register_value & 0xFF));
    return static_cast<uint8_t>(in_.size());
  }
  int available() { return static_cast<int>(in_.size()); }
  int read() {
    if (in_.empty()) return -1;
    const int next = in_.front();
    in_.pop_front();
    return next;
  }

 private:
  uint8_t address_ = 0;
  std::vector<uint8_t> out_;
  std::deque<int> in_;
};

inline TwoWire Wire;

#endif  // HOST_WIRE_STUB_H

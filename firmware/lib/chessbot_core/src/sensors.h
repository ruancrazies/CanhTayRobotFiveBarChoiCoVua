// The two AS5600 angle sensors read through the ADS1115 (docs/SPEC.md section 4.3), as plain logic with no hardware access:
// a non-blocking scanner, the ratio r = V_OUT / V_A2, the angle theta = k * r * 360 + b, block averaging, and the fault rules.
//
// SensorScanner::step() is called on every pass of the main loop. It walks through the three ADS1115 channels (alpha, beta, Vdd)
// as a small state machine and does AT MOST ONE register access (an I2C write, or a pointer write + two-byte read) per call, never waiting for a conversion:
//   kStart  -> write the config word that starts a single-shot conversion of the channel
//   kWait   -> do nothing until the conversion time has passed
//   kPoll   -> read the config register until the OS bit says "done"
//   kFetch  -> read the conversion register, then go on to the next channel
// A scan is complete when all three channels have been read. Every scan is checked, and ``average_samples`` consecutive good scans
// are averaged (block average: the readings of the block are summed, and the angle is published once per block) into the reading
// that POS reports and that HOME will use.
//
// Faults (sticky until restart()):
//   kRange    r of a sensor is below r_min or above r_max (a missing magnet, a cut wire, a short): SPEC 4.3 "SENSOR_FAULT"
//   kVdd      V_A2 is below vdd_min_v, so r means nothing
//   kNoAnswer no conversion has completed for no_answer_ms (the ADS1115 does not answer, the bus hangs, a wire is cut)
// The processor turns a fault into the controlled stop and the alarm.
#ifndef CHESSBOT_SENSORS_H
#define CHESSBOT_SENSORS_H

#include <stdint.h>

#include "ads1115.h"
#include "motion.h"
#include "project_headers.h"

namespace chessbot {

struct SensorConfig {
  bool enabled;                        // electrical.ads1115.enabled (BENCH ONLY false)
  uint8_t alpha_channel;               // ADS1115 channel of AS5600 #1 (alpha)
  uint8_t beta_channel;                // ADS1115 channel of AS5600 #2 (beta)
  uint8_t vdd_channel;                 // ADS1115 channel of the Vdd reference
  double r_min;                        // SENSOR_FAULT below this r
  double r_max;                        // SENSOR_FAULT above this r
  double vdd_min_v;                    // SENSOR_FAULT when V_A2 is below this
  uint16_t average_samples;            // scans per published reading (at least 1)
  uint32_t no_answer_ms;               // no completed conversion for this long: SENSOR_FAULT
  uint16_t data_rate_sps;              // the conversion time is derived from it
  double k[kJointCount];               // per joint (kJointAlpha, kJointBeta)
  double b_deg[kJointCount];

  static SensorConfig from_project();
};

enum class SensorFault : uint8_t { kNone, kRange, kVdd, kNoAnswer };

// theta = k * r * 360 + b (SPEC 4.3).
double sensor_angle_deg(double k, double r, double b_deg);

class SensorScanner {
 public:
  // ``bus`` may be null: there is then no sensor hardware and the scanner is disabled (host fakes).
  SensorScanner(I2cBus* bus, const SensorConfig& config, const Ads1115Config& ads);

  bool enabled() const { return enabled_; }
  // One step of the state machine: at most one register access, never blocking.
  void step(uint32_t now_ms);
  // Forget the fault, the partial block and the published reading, and start the no-answer timer again (RESET).
  void restart(uint32_t now_ms);

  // A reading has been published (a full block of good scans). False after a fault or a restart until the next block.
  bool has_reading() const { return has_reading_; }
  // The published angle of ``joint`` (kJointAlpha or kJointBeta), 0 when there is no reading.
  double angle_deg(uint8_t joint) const { return has_reading_ ? angle_deg_[joint] : double{}; }
  double r(uint8_t joint) const { return has_reading_ ? r_[joint] : double{}; }
  SensorFault fault() const { return fault_; }
  uint32_t completed_scans() const { return scans_; }
  // The value of completed_scans() when the published reading was completed: all the scans of its block are at or before it, and the
  // last average_samples of them are after it minus average_samples. HOME uses it to be sure a reading was taken with the joints at rest.
  uint32_t reading_scan() const { return reading_scan_; }
  uint16_t average_samples() const { return config_.average_samples; }
  bool usable() const { return enabled_ && fault_ == SensorFault::kNone; }

 private:
  enum class State : uint8_t { kStart, kWait, kPoll, kFetch };
  static constexpr uint8_t kAlphaSlot = 0;
  static constexpr uint8_t kBetaSlot = 1;
  static constexpr uint8_t kVddSlot = 2;
  static constexpr uint8_t kChannels = kVddSlot + 1;  // alpha, beta, Vdd

  void finish_scan();
  void set_fault(SensorFault fault);

  Ads1115 ads_;
  SensorConfig config_;
  bool enabled_;
  bool started_;
  State state_;
  uint8_t slot_;                       // 0..2: the channel being read
  uint8_t channel_of_[kChannels];
  uint32_t conversion_ms_;
  uint32_t next_action_ms_;
  uint32_t last_progress_ms_;          // the last time a conversion completed (or the start)
  double volts_[kChannels];
  double sum_r_[kJointCount];
  uint16_t block_count_;
  bool has_reading_;
  double angle_deg_[kJointCount];
  double r_[kJointCount];
  SensorFault fault_;
  uint32_t scans_;
  uint32_t reading_scan_;
};

}  // namespace chessbot

#endif  // CHESSBOT_SENSORS_H

#include "sensors.h"

#include "project_headers.h"

namespace chessbot {

namespace {
constexpr double kDegreesPerTurn = 360.0;  // the AS5600 output spans one full turn (SPEC 4.3)
}  // namespace

SensorConfig SensorConfig::from_project() {
  SensorConfig config;
  config.enabled = config::kAds1115Enabled;
  config.alpha_channel = config::kAdcChannelAlpha;
  config.beta_channel = config::kAdcChannelBeta;
  config.vdd_channel = config::kAdcChannelVdd;
  config.r_min = config::kSensorRMin;
  config.r_max = config::kSensorRMax;
  config.vdd_min_v = config::kSensorVddMinV;
  config.average_samples = config::kSensorAverageSamples;
  config.no_answer_ms = config::kSensorNoAnswerMs;
  config.data_rate_sps = config::kAds1115DataRateSps;
  config.k[kJointAlpha] = config::kSensorAlphaK;
  config.k[kJointBeta] = config::kSensorBetaK;
  config.b_deg[kJointAlpha] = config::kSensorAlphaBDeg;
  config.b_deg[kJointBeta] = config::kSensorBetaBDeg;
  return config;
}

double sensor_angle_deg(double k, double r, double b_deg) { return k * r * kDegreesPerTurn + b_deg; }

SensorScanner::SensorScanner(I2cBus* bus, const SensorConfig& config, const Ads1115Config& ads)
    : ads_(bus, ads),
      config_(config),
      enabled_(config.enabled && bus != nullptr),
      started_(false),
      state_(State::kStart),
      slot_(0),
      channel_of_{config.alpha_channel, config.beta_channel, config.vdd_channel},
      conversion_ms_(ads1115::conversion_time_ms(config.data_rate_sps)),
      next_action_ms_(0),
      last_progress_ms_(0),
      volts_{0, 0, 0},
      sum_r_{0, 0},
      block_count_(0),
      has_reading_(false),
      angle_deg_{0, 0},
      r_{0, 0},
      fault_(SensorFault::kNone),
      scans_(0),
      reading_scan_(0) {}

void SensorScanner::restart(uint32_t now_ms) {
  started_ = true;
  state_ = State::kStart;
  slot_ = 0;
  next_action_ms_ = now_ms;
  last_progress_ms_ = now_ms;
  sum_r_[kJointAlpha] = sum_r_[kJointBeta] = 0;
  block_count_ = 0;
  has_reading_ = false;
  fault_ = SensorFault::kNone;
}

void SensorScanner::set_fault(SensorFault fault) {
  fault_ = fault;
  has_reading_ = false;  // a faulty sensor system has no trustworthy reading
  block_count_ = 0;
  sum_r_[kJointAlpha] = sum_r_[kJointBeta] = 0;
}

void SensorScanner::step(uint32_t now_ms) {
  if (!enabled_ || fault_ != SensorFault::kNone) {
    return;
  }
  if (!started_) {
    restart(now_ms);  // the no-answer timer starts with the first step
  }
  if (static_cast<uint32_t>(now_ms - last_progress_ms_) >= config_.no_answer_ms) {
    set_fault(SensorFault::kNoAnswer);
    return;
  }
  switch (state_) {
    case State::kStart:
      if (static_cast<int32_t>(now_ms - next_action_ms_) < 0) {
        return;
      }
      if (ads_.start(channel_of_[slot_])) {
        state_ = State::kWait;
        next_action_ms_ = now_ms + conversion_ms_;
      } else {
        next_action_ms_ = now_ms + 1;  // no answer: try again on the next millisecond, never in a tight loop
      }
      return;
    case State::kWait:
      if (static_cast<int32_t>(now_ms - next_action_ms_) >= 0) {
        state_ = State::kPoll;
      }
      return;
    case State::kPoll:
      switch (ads_.poll()) {
        case Ads1115::Poll::kReady:
          state_ = State::kFetch;
          return;
        case Ads1115::Poll::kBusy:
        case Ads1115::Poll::kError:
          state_ = State::kWait;  // look again on the next millisecond
          next_action_ms_ = now_ms + 1;
          return;
      }
      return;
    case State::kFetch: {
      double volts = 0;
      if (!ads_.read_volts(&volts)) {
        state_ = State::kWait;
        next_action_ms_ = now_ms + 1;
        return;
      }
      volts_[slot_] = volts;
      last_progress_ms_ = now_ms;  // a conversion completed: the chip is answering
      state_ = State::kStart;
      next_action_ms_ = now_ms;
      ++slot_;
      if (slot_ >= kChannels) {
        slot_ = 0;
        finish_scan();
      }
      return;
    }
  }
}

void SensorScanner::finish_scan() {
  ++scans_;
  const double vdd = volts_[kVddSlot];
  if (vdd < config_.vdd_min_v) {
    set_fault(SensorFault::kVdd);
    return;
  }
  const double r_alpha = volts_[kAlphaSlot] / vdd;
  const double r_beta = volts_[kBetaSlot] / vdd;
  if (r_alpha < config_.r_min || r_alpha > config_.r_max || r_beta < config_.r_min || r_beta > config_.r_max) {
    set_fault(SensorFault::kRange);
    return;
  }
  sum_r_[kJointAlpha] += r_alpha;
  sum_r_[kJointBeta] += r_beta;
  ++block_count_;
  if (block_count_ >= config_.average_samples) {
    for (uint8_t joint = 0; joint < kJointCount; ++joint) {
      r_[joint] = sum_r_[joint] / block_count_;
      angle_deg_[joint] = sensor_angle_deg(config_.k[joint], r_[joint], config_.b_deg[joint]);
      sum_r_[joint] = 0;
    }
    block_count_ = 0;
    has_reading_ = true;
    reading_scan_ = scans_;
  }
}

}  // namespace chessbot

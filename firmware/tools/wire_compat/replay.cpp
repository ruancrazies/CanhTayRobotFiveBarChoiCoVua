// HOST-ONLY replay of command lines through the real firmware core (lib/chessbot_core), for
// tools/wire_compat/wire_compat.py. It is not part of any PlatformIO build.
//
// stdin: one command line per input line. The line "#NEW" starts a fresh device (power-up state); "#NEW bench"
// starts one with motion.bench_move_without_homing on. The line "@finish" is not a command: the (faked) joints
// arrive at the targets they were started towards, Z arrives at the switch it drives to (unless "@zstall" was sent), time
// runs on by FINISH_MS, and the core is polled (a WAIT may owe its done, a Z move its done or its timeout).
// The line "@advance" lets time run on by kAdvanceSteps x kFinishStepMs (300 ms) with the core polled but nothing arriving: a Z
// move is then somewhere in the middle of its travel. The line "@zturning" is not a command either: the core's reply is "zturning=1"
// when the Z motor is being driven (raise or lower) and "zturning=0" when it is braked or off.
// "@moment" lets 100 ms pass (a Z carriage that left its switch reads MID).
// Sensors: a fake ADS1115 (healthy: Vdd 3.3 V, A1 at half of it, A0 at a quarter) sits behind the hardware, and the core's
// sensor scanner is polled once per simulated millisecond. "@sensors" lets one second pass (a first reading is published),
// "@sensorsilent" makes the chip stop answering and lets the no-answer time pass, "@sensorrange" puts an output at 1 % of Vdd
// (r below the fault threshold) and lets a block of scans pass, "@sensorfix" makes the chip healthy again (RESET restarts the scanner).
// The line "@zstall" makes the Z motor turn without ever reaching a switch (a stuck carriage). "@both" presses both limit
// switches (the debounce window passes) and "@clear" puts the carriage back on the top switch alone.
// stdout, per input line:
//   > <the line as given>
//   < <one line per reply the core wrote, in order>
//   = drivers=<0|1> estop=<0|1> homed=<0|1>      (the core's state after the line)
// The first output line is "FW <firmware version>", so the Python side can give the simulator the same one.
//
// The clock starts at 0 and runs on by 100 ms per command line (nothing here exercises the heartbeat). After every
// command line the core is polled (poll_motion, poll_z), as loop() does, so a queued MOVE starts at once; it then runs
// until "@finish". The carriage of a new device rests on the top switch, settled for the debounce window, so Z reads TOP
// like the simulator's initial Z does.
#include <stdio.h>
#include <string.h>

#include "chessbot_core.h"
#include "config.h"

namespace {

class PrintSink : public chessbot::ResponseSink {
 public:
  void write_line(const char* line) override { printf("< %s\n", line); }
};

// A fake ADS1115: a conversion started by a config write is ready at once; reading the config register says so (OS bit set).
class FakeChip : public chessbot::I2cBus {
 public:
  static constexpr uint8_t kBeta = chessbot::config::kAdcChannelBeta;
  static constexpr uint8_t kAlpha = chessbot::config::kAdcChannelAlpha;
  static constexpr uint8_t kVdd = chessbot::config::kAdcChannelVdd;
  static constexpr uint8_t kChannels = 4;
  static constexpr uint8_t kRegisterConversion = 0;
  static constexpr uint8_t kRegisterConfig = 1;
  static constexpr unsigned kMuxShift = 12;
  static constexpr unsigned kMuxMask = 7;
  static constexpr unsigned kMuxSingleEndedBase = 4;  // MUX code 100 = AIN0 against GND
  static constexpr uint16_t kOsBit = 0x8000;
  static constexpr double kFullScaleV = 4.096;  // the PGA of settings.yaml (the replay asserts it below)
  static constexpr double kCodes = 32768.0;
  static constexpr double kRound = 0.5;

  double volts[kChannels] = {0.0, 0.0, 0.0, 0.0};
  bool present = true;

  FakeChip() { healthy(); }
  void healthy() {
    present = true;
    volts[kVdd] = 3.3;
    volts[kAlpha] = volts[kVdd] / 2;  // r = 0.5
    volts[kBeta] = volts[kVdd] / 4;   // r = 0.25
  }
  bool write_register(uint8_t, uint8_t reg, uint16_t value) override {
    if (!present) return false;
    if (reg == kRegisterConfig) {
      const unsigned channel = ((value >> kMuxShift) & kMuxMask) - kMuxSingleEndedBase;
      const double raw = volts[channel] / kFullScaleV * kCodes;
      conversion_ = static_cast<uint16_t>(static_cast<int16_t>(raw + (raw >= 0 ? kRound : -kRound)));
      config_ = static_cast<uint16_t>(value | kOsBit);
    }
    return true;
  }
  bool read_register(uint8_t, uint8_t reg, uint16_t* value) override {
    if (!present) return false;
    *value = reg == kRegisterConversion ? conversion_ : config_;
    return true;
  }

 private:
  uint16_t conversion_ = 0;
  uint16_t config_ = kOsBit;
};

// Joints that move only when told: a started move keeps running until finish(); the steps issued stay where they
// were until then (POS is compared after "@finish" only).
class FakeHardware : public chessbot::HardwareOps {
 public:
  // Z: the carriage rests on the top switch. Driving it away releases that switch at once; it reaches the other switch
  // on the next arrive_z() unless it is stuck.
  bool top_switch = true;
  bool bottom_switch = false;
  bool z_stuck = false;
  chessbot::ZDrive z_drive = chessbot::ZDrive::kCoast;
  void drive_z(chessbot::ZDrive drive, uint8_t) override {
    z_drive = drive;
    if (drive == chessbot::ZDrive::kLower) top_switch = false;
    if (drive == chessbot::ZDrive::kRaise) bottom_switch = false;
  }
  bool limit_actuated(chessbot::ZLimit limit) override { return limit == chessbot::ZLimit::kTop ? top_switch : bottom_switch; }
  void arrive_z() {
    if (z_stuck) return;
    if (z_drive == chessbot::ZDrive::kLower) bottom_switch = true;
    if (z_drive == chessbot::ZDrive::kRaise) top_switch = true;
  }

  FakeChip chip;
  chessbot::I2cBus* i2c_bus() override { return &chip; }

  void set_drivers_enabled(bool) override {}
  void halt_motion_outputs() override { stop_joint_pulses(); }  // (the core brakes Z itself through drive_z)
  void stop_joint_pulses() override { running_ = false; }
  bool start_joint_move(const chessbot::JointMove& move) override {
    for (uint8_t joint = 0; joint < chessbot::kJointCount; ++joint) {
      if (move.runs[joint]) {
        target_[joint] = move.target_steps[joint];
      }
    }
    running_ = true;
    return true;
  }
  void set_joint_origin(uint8_t joint, int32_t steps) override {  // HOME: the step counter becomes the sensor angle
    steps_[joint] = steps;
    target_[joint] = steps;
  }
  bool joints_running() override { return running_; }
  int32_t joint_steps_issued(uint8_t joint) override { return steps_[joint]; }
  void finish() {
    if (running_) {
      for (uint8_t joint = 0; joint < chessbot::kJointCount; ++joint) {
        steps_[joint] = target_[joint];
      }
    }
    running_ = false;
  }

 private:
  bool running_ = false;
  int32_t steps_[chessbot::kJointCount] = {0, 0};
  int32_t target_[chessbot::kJointCount] = {0, 0};
};

constexpr uint32_t kSensorStepMs = 1;  // the scanner is polled once per millisecond of simulated time
constexpr uint32_t kSensorsMs = 1000;
constexpr uint32_t kRangeMs = 1000;    // more than a block of scans at the rate of settings.yaml
constexpr uint32_t kLineMs = 100;     // the clock advance of one command line (more than the debounce window)
constexpr uint32_t kFinishStepMs = 100;
constexpr int kAdvanceSteps = 3;      // "@advance": 300 ms
constexpr int kFinishSteps = 200;     // "@finish" lets 20 s pass in steps: more than the HOME Z timeout (3 x the full travel)

chessbot::MotionConfig motion_config(bool bench) {
  chessbot::MotionConfig motion = chessbot::MotionConfig::from_project();
  motion.bench_move_without_homing = bench;
  return motion;
}

}  // namespace

int main() {
  PrintSink sink;
  FakeHardware* hardware = new FakeHardware();
  bool bench = false;
  chessbot::CommandProcessor* processor = new chessbot::CommandProcessor(&sink, hardware, motion_config(bench));
  printf("FW %s\n", chessbot::config::kFirmwareVersion);
  uint32_t now = 0;
  auto advance = [&](uint32_t ms) {  // time runs on; the sensor scanner takes its step every millisecond
    for (uint32_t elapsed = 0; elapsed < ms; elapsed += kSensorStepMs) {
      now += kSensorStepMs;
      processor->poll_sensors(now);
    }
  };
  auto settle = [&]() {  // the debounce window passes with the top switch pressed
    processor->poll_z(now);
    advance(kLineMs);
    processor->poll_z(now);
  };
  settle();

  char buffer[512];
  while (fgets(buffer, sizeof(buffer), stdin) != nullptr) {
    size_t length = strlen(buffer);
    while (length > 0 && (buffer[length - 1] == '\n' || buffer[length - 1] == '\r')) {
      buffer[--length] = '\0';
    }
    if (strncmp(buffer, "#NEW", 4) == 0) {
      delete processor;
      delete hardware;
      hardware = new FakeHardware();
      bench = strcmp(buffer, "#NEW bench") == 0;
      processor = new chessbot::CommandProcessor(&sink, hardware, motion_config(bench));
      now = 0;
      settle();
      printf("%s\n", buffer);
      continue;
    }
    printf("> %s\n", buffer);
    if (strcmp(buffer, "@finish") == 0) {
      for (int step = 0; step < kFinishSteps; ++step) {  // every queued MOVE runs to its end, as loop() would let them
        hardware->finish();
        hardware->arrive_z();
        advance(kFinishStepMs);
        processor->poll_motion();
        processor->poll_z(now);
      }
    } else if (strcmp(buffer, "@advance") == 0) {
      for (int step = 0; step < kAdvanceSteps; ++step) {
        now += kFinishStepMs;
        processor->poll_motion();
        processor->poll_z(now);
      }
    } else if (strcmp(buffer, "@zturning") == 0) {
      const bool turning = hardware->z_drive == chessbot::ZDrive::kRaise || hardware->z_drive == chessbot::ZDrive::kLower;
      printf("< zturning=%d\n", turning ? 1 : 0);
    } else if (strcmp(buffer, "@zstall") == 0) {
      hardware->z_stuck = true;
    } else if (strcmp(buffer, "@moment") == 0) {
      advance(kLineMs);
      processor->poll_z(now);
    } else if (strcmp(buffer, "@sensors") == 0) {
      advance(kSensorsMs);
    } else if (strcmp(buffer, "@sensorsilent") == 0) {
      hardware->chip.present = false;
      advance(chessbot::config::kSensorNoAnswerMs + kLineMs);
    } else if (strcmp(buffer, "@sensorrange") == 0) {
      hardware->chip.volts[FakeChip::kAlpha] = hardware->chip.volts[FakeChip::kVdd] / 100;
      advance(kRangeMs);
    } else if (strcmp(buffer, "@sensorfix") == 0) {
      hardware->chip.healthy();
    } else if (strcmp(buffer, "@both") == 0 || strcmp(buffer, "@clear") == 0) {
      const bool both = strcmp(buffer, "@both") == 0;
      hardware->top_switch = true;
      hardware->bottom_switch = both;
      for (int step = 0; step < 2; ++step) {  // the debounce window passes
        advance(kLineMs);
        processor->poll_z(now);
      }
    } else {
      advance(kLineMs);
      processor->handle_line(buffer, now);
      processor->poll_motion();
      processor->poll_z(now);
    }
    const chessbot::DeviceState& state = processor->state();
    printf("= drivers=%d estop=%d homed=%d\n", state.drivers_enabled() ? 1 : 0, state.estop() ? 1 : 0, state.homed() ? 1 : 0);
  }
  delete processor;
  delete hardware;
  return 0;
}

// Command dispatch for the hardware-independent core. It owns the state flags and the command queue,
// decides every reply, and reaches the hardware only through the two small interfaces below, so host
// tests run it with fakes.
//
// Stage 4a implements INFO, PING, ENABLE, DISABLE, ESTOP and RESET. Stage 4b-1 (S1) adds the joint commands MOVE,
// ACCEL, WAIT and POS, S2 the Z commands ZUP, ZDOWN and ZSTOP, S3 GRIP, S4 the sensors, S5 HOME and the heartbeat.
//
// Order of checks for a line (SPEC 5.2, "Order of checks"; CB_CHECK_ORDER in protocol.h; the same order as the
// PC simulator, desktop_app/hardware/esp32_simulator.py). The first check that fails decides the reply:
//   0. blank line: no reply                     1. unknown command: error:1
//   2. bad parameter: error:2 (also: a MOVE outside the joint soft limits or with F above the speed ceiling, an ACCEL
//      above the acceleration ceiling, a GRIP outside the servo angle range, a HOME that needs Z while the travel time
//      is not measured)
//   3. in ESTOP and not accepted there: error:5
//   4. needs the joint drivers and they are disabled: error:6 (MOVE; HOME with no flag or with AB; not HOME Z)
//   5. needs a homed arm: error:4 (MOVE: not homed, Z not at TOP, or a HOME running; HOME AB: Z not at TOP; HOME that moves
//      the joints: the sensors are disabled or faulty, it needs their angles)
//   6. the motion queue is full: error:3 (MOVE)
//   7. the command itself
// With motion.bench_move_without_homing the homed part of check 5 is skipped for MOVE (BENCH ONLY).
// While the ESTOP flag is set only POS, INFO, PING, ZSTOP, ESTOP, RESET and DISABLE are accepted (SPEC 5.1;
// declared once as CB_ESTOP_ACCEPTED in protocol.h). ENABLE is refused with error:5 until RESET.
//
// DISABLE (SPEC 5.1, "DISABLE rules") stops the joint pulses, clears the whole motion queue, drives the ENA pins
// to the disabled level and clears the homed flags. ESTOP, RESET, a heartbeat timeout and a new HOME
// clear the queue through the same clear_motion_queue(), which is also where a pending WAIT loses its done
// (SPEC 5.1, "Cancelled done"): one rule, one place.
//
// HOME (SPEC 10.2, "Homing"): ok, then Z up at the slow homing duty until limit #1, then (when the joints are part of it) the
// step origin of both joints is set from the averaged AS5600 angles once the joints are at rest, with NO joint motion; then
// the homed flags are set and done is sent. Anything that stops Z or the joints on the way (ZSTOP, a new Z move, DISABLE, ESTOP,
// RESET, an alarm, the heartbeat) aborts it: no done, homing stays mandatory.
#ifndef CHESSBOT_COMMAND_PROCESSOR_H
#define CHESSBOT_COMMAND_PROCESSOR_H

#include <stdint.h>

#include "command_parser.h"
#include "command_queue.h"
#include "device_state.h"
#include "motion.h"
#include "sensors.h"
#include "servo.h"
#include "z_axis.h"
#include "project_headers.h"

namespace chessbot {

// Where replies go. The implementation adds the line terminator.
class ResponseSink {
 public:
  virtual ~ResponseSink() {}
  virtual void write_line(const char* line) = 0;
};

// The few things the core asks the hardware to do.
class HardwareOps {
 public:
  virtual ~HardwareOps() {}
  // Drive both TB6600 ENA pins (true = driver enabled).
  virtual void set_drivers_enabled(bool enabled) = 0;
  // Stop every motion output at once: joint pulses and the Z motor. Must NEVER touch the TB6600 ENA pins
  // (SPEC 10.2: the drivers stay enabled in an ESTOP or a heartbeat timeout).
  virtual void halt_motion_outputs() = 0;
  // Stop the joint pulses only; Z is left alone (DISABLE does not stop a running Z move or a Z-only HOME).
  // Must not touch the ENA pins either: DISABLE drives those itself, after the pulses have stopped.
  virtual void stop_joint_pulses() = 0;
  // Start both joints towards the absolute step counts of ``move`` (only the joints with ``runs`` set), each with its
  // own speed and acceleration. Returns at once; the joints keep running until they arrive or are stopped. Returns
  // false when the board could not start the move (it must then have stopped both joints); the core treats that as a
  // fault and does an ESTOP, so a move that never ran is never reported as finished.
  virtual bool start_joint_move(const JointMove& move) = 0;
  // True while either joint still has steps to issue.
  virtual bool joints_running() = 0;
  // Steps issued so far on ``joint`` (kJointAlpha or kJointBeta), counted from power-up; it follows the joint while it
  // runs and equals the target once it has arrived.
  virtual int32_t joint_steps_issued(uint8_t joint) = 0;
  // Drive the Z motor (L298): kRaise / kLower at ``duty_percent``, kBrake (ENA fully on, IN1 equal IN2) and kCoast (all
  // pins LOW). Called whenever the wanted drive or duty changes. The limit-switch interrupt on the board may stop the
  // motor sooner than this call does (it makes IN1 equal IN2 itself); this call then confirms it.
  virtual void drive_z(ZDrive drive, uint8_t duty_percent) = 0;
  // The RAW level of a limit switch: true = actuated (pressed, or the wire is broken).
  virtual bool limit_actuated(ZLimit limit) = 0;
  // Set the gripper servo pulse as LEDC duty ticks (ServoConfig::duty_ticks). The board gives the servo NO pulse at all
  // until the first call (the pin is held LOW from boot), and the first call starts the 50 Hz signal already at the
  // wanted width, so the servo never twitches at power-up. Not pure: the fakes of the earlier stages need no servo.
  virtual void set_servo_duty(uint32_t duty_ticks) { (void)duty_ticks; }
  // Stop both joints with their deceleration ramp (a controlled stop): the pulses end when the motors are at rest. The drivers
  // stay enabled and Z is not touched. Not pure: the default is the abrupt stop of stop_joint_pulses().
  virtual void decelerate_joints() { stop_joint_pulses(); }
  // The joint ``joint`` is at rest and is at the angle that ``steps`` stand for: set its step counter to that number WITHOUT moving it
  // (HOME's step origin from the AS5600 angle). Not pure: the fakes of the earlier stages need no counter.
  virtual void set_joint_origin(uint8_t joint, int32_t steps) {
    (void)joint;
    (void)steps;
  }
  // The I2C bus the ADS1115 is on, or null when the board has none (the host fakes): the sensors are then not read and there is
  // no SENSOR_FAULT. The board returns its Wire bus when electrical.ads1115.enabled is true.
  virtual I2cBus* i2c_bus() { return nullptr; }
};

// Defined by the unit tests only, to preset the device state (stage 4a has no HOME that could set the homed
// flags). Nothing in the firmware uses it.
struct CommandProcessorTestPeer;

class CommandProcessor {
 public:
  CommandProcessor(ResponseSink* sink, HardwareOps* hardware, const MotionConfig& motion = MotionConfig::from_project(),
                   const ZConfig& z = ZConfig::from_project(), const ServoConfig& servo = ServoConfig::from_project(),
                   const SensorConfig& sensors = SensorConfig::from_project(),
                   const Ads1115Config& ads1115 = Ads1115Config::from_project());

  // One framed line (no terminator). ``now_ms`` is the free-running millisecond clock.
  void handle_line(const char* line, uint32_t now_ms);
  // The framer reported an unusable line (too long, not printable ASCII): error:1.
  void handle_bad_frame();

  // Heartbeat watchdog step (the main loop calls it on every pass). PING arms it; a gap longer than the timeout is a CONTROLLED
  // stop, not an ESTOP: both joints decelerate, Z is braked, the queue is cleared, the drivers stay enabled, HB_TIMEOUT is
  // latched (homing becomes mandatory) and !alarm:HB_TIMEOUT is sent once. Then it waits for the PC (a PING arms it again).
  void tick(uint32_t now_ms);

  // The main loop calls this between lines: a finished MOVE leaves the queue, the next one starts, and the done of a
  // WAIT is sent once the queue has drained. The running MOVE stays in the queue until it has finished, so it counts
  // toward the depth (SPEC 5.2).
  void poll_motion();

  // The main loop calls this on every pass: it reads the limit switches, runs the Z logic and reports what happened
  // (done of a ZUP / ZDOWN, !alarm:Z_TIMEOUT, !alarm:LIMIT_Z, which is also an emergency stop of everything).
  void poll_z(uint32_t now_ms);

  // The main loop calls this on every pass: one step of the sensor scanner (at most one register access). A SENSOR_FAULT (r out of
  // range, Vdd too low, or the ADS1115 stopped answering) makes the controlled stop: both joints decelerate, Z is braked, the
  // queue is cleared, homing becomes mandatory and !alarm:SENSOR_FAULT is sent once. It is not an ESTOP. RESET starts the scanner again.
  // It also takes the step of a HOME that is waiting for the joints to come to rest and for a reading taken after that.
  void poll_sensors(uint32_t now_ms);

  // Put a MOVE in the motion queue together with the ACCEL that is current now. A full queue answers error:3 and
  // returns false (the command is NOT queued); on success it returns true and sends nothing (the caller sends ok).
  bool try_enqueue(const Command& command);

  const DeviceState& state() const { return state_; }
  const HeartbeatWatchdog& watchdog() const { return watchdog_; }
  const CommandQueue& queue() const { return queue_; }

 private:
  friend struct CommandProcessorTestPeer;

  void send_ok();
  void send_error(protocol::ErrorCode code);
  void send_alarm(protocol::AlarmCode code);
  void send_line(bool formatted, const char* line);

  // The one place that empties the motion queue (DISABLE, ESTOP, RESET, heartbeat timeout; a new HOME from 4b).
  void clear_motion_queue();
  // The checks 4 to 6 of the order above for a parsed command; true when it may go on to run. Sends the error
  // itself when it refuses.
  bool passes_gates(const Command& command);
  // The parts of a HOME command: no flag means both.
  static bool homing_moves_z(const Command& command);
  static bool homing_moves_joints(const Command& command);

  // Check 2 beyond the parser: the joint soft limits, the speed and acceleration ceilings. Sends error:2 and returns
  // false when the command is out of range.
  bool in_range(const Command& command);
  // Start the oldest queued MOVE on the joints; false when it needed no motion (it is dropped from the queue).
  bool start_next_move();
  double joint_angle_deg(uint8_t joint, int32_t steps) const;
  void send_done();

  void do_info();
  void do_move(const Command& command);
  void do_accel(const Command& command);
  void do_wait();
  void do_pos();
  void do_z_move(bool toward_top, uint32_t now_ms);
  void do_zstop();
  void do_home(const Command& command, uint32_t now_ms);
  // HOME bookkeeping. abort_home() forgets a HOME in progress (no done is ever sent for it).
  void abort_home();
  void complete_home_z_phase(uint32_t now_ms);
  void step_home();
  void do_grip(const Command& command);
  // Give the board the drive and duty the Z logic wants now (only when they changed).
  void apply_z_drive();
  // The emergency stop of an alarm that is not the ESTOP command (LIMIT_Z).
  void emergency_stop_for(protocol::AlarmCode alarm);
  void do_ping(uint32_t now_ms);
  void do_enable(bool enable);
  void do_estop();
  void do_reset(uint32_t now_ms);
  // The controlled stop of an alarm that is not an ESTOP (SENSOR_FAULT): decelerate the joints, brake Z, clear the queue, latch the
  // alarm (homing becomes mandatory), send it. The drivers stay enabled.
  void controlled_stop_for(protocol::AlarmCode alarm);

  ResponseSink* sink_;
  HardwareOps* hardware_;
  MotionConfig motion_;
  ServoConfig servo_;
  SensorScanner sensors_;
  DeviceState state_;
  HeartbeatWatchdog watchdog_;
  CommandQueue queue_;
  ZAxis z_axis_;
  ZDrive z_applied_drive_;
  uint8_t z_applied_duty_;
  double accel_deg_s2_;                      // the ACCEL that is current; before the first ACCEL the ceiling
  double commanded_deg_[kJointCount];        // target angle of the MOVE that started last (0 before the first)
  bool move_running_;                        // the oldest queued MOVE is on the joints
  uint16_t waits_pending_;                   // WAITs that were acknowledged and still owe their done

  enum class HomePhase : uint8_t {
    kNone,
    kZ,           // Z is going up at the homing duty (or waiting out the reversal rule)
    kJointsRest,  // waiting for both joints to come to rest
    kJointsRead,  // at rest: waiting for a reading made entirely after that
  };
  HomePhase home_phase_;
  bool home_wants_joints_;
  uint32_t home_rest_scan_;                  // completed_scans() when the joints were at rest
};

}  // namespace chessbot

#endif  // CHESSBOT_COMMAND_PROCESSOR_H

#include "command_processor.h"

#include "project_headers.h"
#include "response_format.h"

namespace chessbot {

using protocol::AlarmCode;
using protocol::Cmd;
using protocol::ErrorCode;

CommandProcessor::CommandProcessor(ResponseSink* sink, HardwareOps* hardware, const MotionConfig& motion, const ZConfig& z,
                                   const ServoConfig& servo, const SensorConfig& sensors, const Ads1115Config& ads1115)
    : sink_(sink),
      hardware_(hardware),
      motion_(motion),
      servo_(servo),
      sensors_(hardware->i2c_bus(), sensors, ads1115),
      z_axis_(z),
      z_applied_drive_(ZDrive::kCoast),  // the boot state of the pins: every L298 pin LOW (SPEC 10.2)
      z_applied_duty_(0),
      accel_deg_s2_(motion.max_accel_deg_s2),
      commanded_deg_{0, 0},
      move_running_(false),
      waits_pending_(0),
      home_phase_(HomePhase::kNone),
      home_wants_joints_(false),
      home_rest_scan_(0) {}

void CommandProcessor::send_line(bool formatted, const char* line) {
  if (formatted) {
    sink_->write_line(line);
  }
}

void CommandProcessor::send_ok() {
  char line[config::kMaxResponseBytes + 1];
  send_line(format_ok(line, sizeof(line)), line);
}

void CommandProcessor::send_error(ErrorCode code) {
  char line[config::kMaxResponseBytes + 1];
  send_line(format_error(line, sizeof(line), code), line);
}

void CommandProcessor::send_done() {
  char line[config::kMaxResponseBytes + 1];
  send_line(format_done(line, sizeof(line)), line);
}

void CommandProcessor::send_alarm(AlarmCode code) {
  char line[config::kMaxResponseBytes + 1];
  send_line(format_alarm(line, sizeof(line), code), line);
}

void CommandProcessor::handle_bad_frame() { send_error(ErrorCode::kUNRECOGNIZED); }

void CommandProcessor::handle_line(const char* line, uint32_t now_ms) {
  Command command;
  switch (parse_command(line, &command)) {
    case ParseStatus::kEmpty:
      return;
    case ParseStatus::kUnrecognized:
      send_error(ErrorCode::kUNRECOGNIZED);
      return;
    case ParseStatus::kBadParameter:
      send_error(ErrorCode::kBAD_PARAMETER);
      return;
    case ParseStatus::kOk:
      break;
  }

  if (!in_range(command)) {
    return;
  }
  // The ESTOP set is declared once, in protocol.h (CB_ESTOP_ACCEPTED, SPEC 5.1): ENABLE is not in it.
  if (state_.estop() && !protocol::accepted_in_estop(command.id)) {
    send_error(ErrorCode::kIN_ESTOP);
    return;
  }
  if (!passes_gates(command)) {
    return;
  }

  switch (command.id) {
    case Cmd::kINFO:
      do_info();
      return;
    case Cmd::kPING:
      do_ping(now_ms);
      return;
    case Cmd::kENABLE:
      do_enable(true);
      return;
    case Cmd::kDISABLE:
      do_enable(false);
      return;
    case Cmd::kESTOP:
      do_estop();
      return;
    case Cmd::kRESET:
      do_reset(now_ms);
      return;
    case Cmd::kMOVE:
      do_move(command);
      return;
    case Cmd::kACCEL:
      do_accel(command);
      return;
    case Cmd::kWAIT:
      do_wait();
      return;
    case Cmd::kPOS:
      do_pos();
      return;
    case Cmd::kGRIP:
      do_grip(command);
      return;
    case Cmd::kZUP:
      do_z_move(true, now_ms);
      return;
    case Cmd::kZDOWN:
      do_z_move(false, now_ms);
      return;
    case Cmd::kZSTOP:
      do_zstop();
      return;
    case Cmd::kHOME:
      do_home(command, now_ms);
      return;
    case Cmd::kCount:
      send_error(ErrorCode::kUNRECOGNIZED);
      return;
  }
}

void CommandProcessor::clear_motion_queue() {
  // A WAIT that is pending is cancelled here, with no done (SPEC 5.1, "Cancelled done"); the running MOVE is discarded
  // with the rest of the queue (the caller has already stopped the pulses).
  queue_.clear();
  move_running_ = false;
  waits_pending_ = 0;
}

// Check 2 beyond the parser (SPEC 5.2): values that are well-formed but outside what the robot allows.
bool CommandProcessor::in_range(const Command& command) {
  bool fine = true;
  if (command.id == Cmd::kMOVE) {
    fine = motion_.within_limits(command.value("A"), command.value("B")) && motion_.speed_allowed(command.value("F")) &&
           motion_.accel_allowed(accel_deg_s2_);  // an undecided acceleration ceiling (null) refuses every MOVE
  } else if (command.id == Cmd::kACCEL) {
    fine = motion_.accel_allowed(command.value("S"));
  } else if (command.id == Cmd::kGRIP) {
    fine = servo_.angle_allowed(command.value("S"));
  } else if (command.id == Cmd::kHOME) {
    fine = !homing_moves_z(command) || z_axis_.config().configured();  // the Z timeout cannot be computed without the travel time
  }
  if (!fine) {
    send_error(ErrorCode::kBAD_PARAMETER);
  }
  return fine;
}

// Which parts a HOME has. No flag means both; Z alone needs no joint driver and no sensor; AB alone needs Z at TOP.
bool CommandProcessor::homing_moves_z(const Command& command) { return command.has("Z") || !command.has("AB"); }
bool CommandProcessor::homing_moves_joints(const Command& command) { return command.has("AB") || !command.has("Z"); }

// Checks 4 to 6 of the order in command_processor.h, in that order. Only MOVE and HOME have gates; every other
// command passes. HOME that moves only Z (HOME Z, without AB) needs no joint driver, no sensor and is not gated.
bool CommandProcessor::passes_gates(const Command& command) {
  const bool moves_joints = command.id == Cmd::kMOVE || (command.id == Cmd::kHOME && homing_moves_joints(command));
  if (moves_joints && !state_.drivers_enabled()) {
    send_error(ErrorCode::kDRIVERS_DISABLED);
    return false;
  }
  if (command.id == Cmd::kMOVE) {
    // Check 5: not homed (the bench setting skips this part only), a HOME still running, or Z not at TOP (the joints must not move
    // with Z down).
    if ((!state_.homed() && !motion_.bench_move_without_homing) || home_phase_ != HomePhase::kNone ||
        z_axis_.state() != protocol::ZState::kTOP) {
      send_error(ErrorCode::kNOT_HOMED);
      return false;
    }
    if (queue_.full()) {
      send_error(ErrorCode::kQUEUE_FULL);
      return false;
    }
  }
  if (command.id == Cmd::kHOME && homing_moves_joints(command)) {
    // Check 5: HOME AB needs Z at TOP (a HOME with Z takes Z there itself), and any HOME that moves the joints needs the sensor
    // angles for its step origin: a disabled or faulty sensor system cannot give them.
    if ((!homing_moves_z(command) && z_axis_.state() != protocol::ZState::kTOP) || !sensors_.usable()) {
      send_error(ErrorCode::kNOT_HOMED);
      return false;
    }
  }
  return true;
}

void CommandProcessor::do_info() {
  char line[config::kMaxResponseBytes + 1];
  if (format_info(line, sizeof(line), config::kFirmwareVersion)) {
    sink_->write_line(line);
    send_ok();
  }
}

void CommandProcessor::do_move(const Command& command) {
  if (try_enqueue(command)) {
    send_ok();
  }
}

void CommandProcessor::do_accel(const Command& command) {
  accel_deg_s2_ = command.value("S");
  send_ok();
}

// ok now, done when the queue has drained (immediately when it is empty). The done is lost when the queue is cleared
// first: clear_motion_queue() forgets the WAITs.
void CommandProcessor::do_wait() {
  send_ok();
  if (queue_.empty()) {
    send_done();
  } else {
    ++waits_pending_;
  }
}

// The angles are where the pulses issued so far have taken each joint; once a joint has arrived they are exactly the
// angles that were asked for (not rounded to a whole step). SA and SB are the averaged AS5600 angles (SPEC 4.3); they are 0 while
// there is no reading: before the first block of scans is complete, after a SENSOR_FAULT until RESET and a new block, and
// always when the sensors are disabled (electrical.ads1115.enabled false, BENCH ONLY).
void CommandProcessor::do_pos() {
  int32_t steps[kJointCount];
  for (uint8_t joint = 0; joint < kJointCount; ++joint) {
    steps[joint] = hardware_->joint_steps_issued(joint);
  }
  PosReport report;
  report.a_deg = joint_angle_deg(kJointAlpha, steps[kJointAlpha]);
  report.b_deg = joint_angle_deg(kJointBeta, steps[kJointBeta]);
  report.sensor_a_deg = sensors_.angle_deg(kJointAlpha);
  report.sensor_b_deg = sensors_.angle_deg(kJointBeta);
  report.steps_a = steps[kJointAlpha];
  report.steps_b = steps[kJointBeta];
  report.z_state = protocol::name_of(z_axis_.state());
  char line[config::kMaxResponseBytes + 1];
  if (format_pos(line, sizeof(line), report)) {
    sink_->write_line(line);
    send_ok();
  }
}

double CommandProcessor::joint_angle_deg(uint8_t joint, int32_t steps) const {
  return steps == angle_to_steps(motion_, commanded_deg_[joint]) ? commanded_deg_[joint] : steps_to_angle(motion_, steps);
}

void CommandProcessor::poll_motion() {
  for (;;) {
    if (move_running_) {
      if (hardware_->joints_running()) {
        return;
      }
      Command finished;
      queue_.pop(&finished);
      move_running_ = false;
    }
    if (queue_.empty()) {
      break;
    }
    if (start_next_move()) {
      return;
    }
  }
  while (waits_pending_ > 0) {  // the queue has drained: every pending WAIT gets its done
    --waits_pending_;
    send_done();
  }
}

bool CommandProcessor::start_next_move() {
  Command command;
  double accel_deg_s2 = 0;
  if (!queue_.peek(&command, &accel_deg_s2)) {
    return false;
  }
  int32_t current[kJointCount];
  for (uint8_t joint = 0; joint < kJointCount; ++joint) {
    current[joint] = hardware_->joint_steps_issued(joint);
  }
  const double alpha_deg = command.value("A");
  const double beta_deg = command.value("B");
  const JointMove move = plan_joint_move(motion_, current, alpha_deg, beta_deg, command.value("F"), accel_deg_s2);
  commanded_deg_[kJointAlpha] = alpha_deg;
  commanded_deg_[kJointBeta] = beta_deg;
  if (!move.any()) {  // already there: nothing to run
    Command dropped;
    queue_.pop(&dropped);
    return false;
  }
  if (!hardware_->start_joint_move(move)) {
    do_estop();  // the joints could not be started: fail safe (stop, clear the queue, latch ESTOP, !alarm:ESTOP)
    return true;
  }
  move_running_ = true;
  return true;
}

void CommandProcessor::do_ping(uint32_t now_ms) {
  watchdog_.feed(now_ms);
  send_ok();
}

// ENABLE only sets the pins and the flag. DISABLE (SPEC 5.1, "DISABLE rules"), in this order: stop the joint pulses,
// clear the whole queue, drive the ENA pins to the disabled level, clear the homed flags (set_drivers_enabled).
// Z is not touched, so a Z-only HOME and a running ZUP / ZDOWN carry on (stage 4b).
void CommandProcessor::do_enable(bool enable) {
  if (!enable) {
    hardware_->stop_joint_pulses();
    clear_motion_queue();
    if (home_phase_ != HomePhase::kNone && home_wants_joints_) {  // a homing that still needs the joints cannot complete without the drivers
      z_axis_.stop();  // aborted as a ZSTOP aborts a homing: Z stops, the joint part never runs, no done
      apply_z_drive();
      abort_home();
    }
  }
  hardware_->set_drivers_enabled(enable);
  state_.set_drivers_enabled(enable);
  send_ok();
}

// SPEC 10.2: stop the motion outputs, keep the drivers enabled, set the ESTOP flag. Answered by the
// alarm alone (no ok). Repeating it while already in ESTOP is accepted and harmless: the same steps run
// again and the alarm is sent again (SPEC 5.1).
void CommandProcessor::do_estop() {
  hardware_->halt_motion_outputs();
  z_axis_.stop();
  apply_z_drive();
  clear_motion_queue();
  abort_home();
  state_.enter_estop();
  send_alarm(AlarmCode::kESTOP);
}

void CommandProcessor::do_reset(uint32_t now_ms) {
  hardware_->stop_joint_pulses();  // a running MOVE does not survive a RESET (SPEC 5.1, "Cancelled done")
  z_axis_.reset();                 // Z is braked too, and a latched LIMIT_Z is acknowledged
  apply_z_drive();
  clear_motion_queue();
  abort_home();
  state_.reset();
  sensors_.restart(now_ms);  // a latched SENSOR_FAULT is acknowledged too; a fault that is still there comes back by itself
  send_ok();
}

// SPEC 10.2, "Heartbeat": a CONTROLLED stop (both joints decelerate, Z is braked, the queue is cleared), the drivers stay enabled
// (releasing the motors can collapse the arm and drop Z), HB_TIMEOUT is latched so homing is mandatory, and the PC is told once. The
// watchdog is disarmed by the expiry, so a silent PC is reported once; its next PING arms it again.
void CommandProcessor::tick(uint32_t now_ms) {
  if (!watchdog_.poll(now_ms)) {
    return;
  }
  controlled_stop_for(AlarmCode::kHB_TIMEOUT);
}

// ZUP / ZDOWN: ok, then done when the limit switch has been reached (at once when Z is already there). A command against the
// Z move that is running brakes Z and drives the motor the other way after the settling time; a command in the direction Z already
// moves changes nothing (ZAxis::start). Either way the answer is ok, and one done follows for the move that ends. The joint
// drivers play no part: Z is a DC motor. An unmeasured travel time (null in settings.yaml) refuses the move, because the timeout
// cannot be computed.
void CommandProcessor::do_z_move(bool toward_top, uint32_t now_ms) {
  const ZAxis::StartResult result = z_axis_.start(toward_top, now_ms);
  if (result == ZAxis::StartResult::kNotConfigured) {
    send_error(ErrorCode::kBAD_PARAMETER);
    return;
  }
  abort_home();  // this command replaces the Z move of a HOME too: that HOME never completes
  apply_z_drive();
  send_ok();
  if (result == ZAxis::StartResult::kAlreadyThere) {
    send_done();
  }
}

// ZSTOP: stop and brake Z at once; the done of a ZUP / ZDOWN that was running is cancelled, and a HOME in progress is aborted
// (its Z part never finishes, its joint part never runs): no done.
void CommandProcessor::do_zstop() {
  z_axis_.stop();
  abort_home();
  apply_z_drive();
  send_ok();
}

// HOME (SPEC 10.2). The gates have run: drivers (check 4), Z at TOP for AB, usable sensors for the joints (check 5). In order: ok; a
// new HOME clears the queue (SPEC 5.1) and stops the joints with their ramp; the Z part replaces any Z move (the reversal rule
// applies to it like to ZUP / ZDOWN) and raises Z at the homing duty; the joint part follows when Z is at TOP. HOME never enables the
// drivers.
void CommandProcessor::do_home(const Command& command, uint32_t now_ms) {
  const bool want_z = homing_moves_z(command);
  const bool want_joints = homing_moves_joints(command);
  send_ok();
  abort_home();                     // a HOME that was running is replaced
  hardware_->decelerate_joints();
  clear_motion_queue();
  home_wants_joints_ = want_joints;
  if (want_joints) {
    state_.set_homed_joints(false);
  }
  if (!want_z) {  // joints only: Z is already at TOP (checked by the gate)
    home_phase_ = HomePhase::kJointsRest;
    step_home();
    return;
  }
  state_.set_homed_z(false);
  home_phase_ = HomePhase::kZ;
  const ZAxis::StartResult result = z_axis_.start(true, now_ms, ZMoveKind::kHoming);
  apply_z_drive();  // brakes a Z move that was running and is already at the top, or drives the raise (or the reversal brake)
  if (result == ZAxis::StartResult::kAlreadyThere) {
    complete_home_z_phase(now_ms);
  }
}

void CommandProcessor::abort_home() { home_phase_ = HomePhase::kNone; }

// Z is at TOP (the limit switch, debounced): Z is homed. A HOME of Z alone is finished; with the joints it goes on.
void CommandProcessor::complete_home_z_phase(uint32_t now_ms) {
  (void)now_ms;
  state_.set_homed_z(true);
  if (!home_wants_joints_) {
    home_phase_ = HomePhase::kNone;
    send_done();
    return;
  }
  home_phase_ = HomePhase::kJointsRest;
  step_home();
}

// The joint part of HOME, no joint motion at all: wait until both joints are at rest, then until the sensors have published a reading
// whose every scan was taken after that, then make the step counter of each joint the number of steps of the measured angle. Called
// from poll_sensors(), so it runs with the scanner; a sensor fault aborts it first (controlled_stop_for).
void CommandProcessor::step_home() {
  if (home_phase_ == HomePhase::kJointsRest) {
    if (hardware_->joints_running()) {
      return;
    }
    home_rest_scan_ = sensors_.completed_scans();
    home_phase_ = HomePhase::kJointsRead;
  }
  if (home_phase_ != HomePhase::kJointsRead) {
    return;
  }
  // A reading made entirely after the rest: a block of average_samples scans, and one scan more because the scan that was in
  // progress at the moment of rest started before it. A signed difference: the reading may be OLDER than the rest (a negative
  // number), which must never count as enough scans.
  const int32_t scans_since_rest = static_cast<int32_t>(sensors_.reading_scan() - home_rest_scan_);
  if (!sensors_.has_reading() || scans_since_rest <= static_cast<int32_t>(sensors_.average_samples())) {
    return;
  }
  for (uint8_t joint = 0; joint < kJointCount; ++joint) {
    const double angle = sensors_.angle_deg(joint);
    hardware_->set_joint_origin(joint, angle_to_steps(motion_, angle));
    commanded_deg_[joint] = angle;
  }
  state_.set_homed_joints(true);
  home_phase_ = HomePhase::kNone;
  send_done();
}

// GRIP: ok at once (the servo gives no feedback; the PC waits the settle time, commander.grip_settle_ms). Allowed in
// every state except ESTOP and needs neither the drivers nor homing: the gripper is not a joint. Z is not checked
// either: the PC sequences GRIP with Z down. Out-of-range angles were refused in check 2 (in_range).
void CommandProcessor::do_grip(const Command& command) {
  hardware_->set_servo_duty(servo_.duty_ticks(command.value("S")));
  send_ok();
}

void CommandProcessor::apply_z_drive() {
  const ZDrive drive = z_axis_.drive();
  const uint8_t duty = z_axis_.duty_percent();
  if (drive != z_applied_drive_ || duty != z_applied_duty_) {
    z_applied_drive_ = drive;
    z_applied_duty_ = duty;
    hardware_->drive_z(drive, duty);
  }
}

void CommandProcessor::emergency_stop_for(AlarmCode alarm) {
  hardware_->halt_motion_outputs();
  z_axis_.stop();
  apply_z_drive();
  clear_motion_queue();
  abort_home();
  state_.trip(alarm);
  send_alarm(alarm);
}

void CommandProcessor::controlled_stop_for(AlarmCode alarm) {
  hardware_->decelerate_joints();  // a ramp, not a hard stop; the drivers stay enabled
  z_axis_.stop();
  apply_z_drive();
  clear_motion_queue();
  abort_home();
  state_.raise_alarm(alarm);
  send_alarm(alarm);
}

void CommandProcessor::poll_sensors(uint32_t now_ms) {
  sensors_.step(now_ms);
  if (sensors_.fault() != SensorFault::kNone && !state_.alarm_latched(AlarmCode::kSENSOR_FAULT)) {
    controlled_stop_for(AlarmCode::kSENSOR_FAULT);
  }
  if (home_phase_ == HomePhase::kJointsRest || home_phase_ == HomePhase::kJointsRead) {
    step_home();
  }
}

void CommandProcessor::poll_z(uint32_t now_ms) {
  const ZEvent event = z_axis_.poll(now_ms, hardware_->limit_actuated(ZLimit::kTop), hardware_->limit_actuated(ZLimit::kBottom));
  apply_z_drive();
  switch (event) {
    case ZEvent::kNone:
      return;
    case ZEvent::kDone:
      if (home_phase_ == HomePhase::kZ) {  // the Z part of a HOME: not an answer of its own, the HOME goes on
        complete_home_z_phase(now_ms);
        return;
      }
      send_done();
      return;
    case ZEvent::kTimeout:  // Z is braked; homing is mandatory (SPEC 5.3), and a HOME that was waiting for Z is over
      abort_home();
      state_.raise_alarm(AlarmCode::kZ_TIMEOUT);
      send_alarm(AlarmCode::kZ_TIMEOUT);
      return;
    case ZEvent::kLimitZ:
      emergency_stop_for(AlarmCode::kLIMIT_Z);
      return;
  }
}

bool CommandProcessor::try_enqueue(const Command& command) {
  if (!queue_.push(command, accel_deg_s2_)) {
    send_error(ErrorCode::kQUEUE_FULL);
    return false;
  }
  return true;
}

}  // namespace chessbot

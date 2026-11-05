// Host check of src/main.cpp (stages 4a and 4b-1 S1, S2, 4b-2 S3, S4, S5) against a recording Arduino stub and a recording model of
// FastAccelStepper (tools/host_main/FastAccelStepper.h):
//  * SPEC 10.2 boot: the first thing setup() does is drive the two TB6600 ENA pins HIGH and the three Z
//    motor pins LOW, before anything else; nothing is sent at boot; the joint steppers are connected right after,
//    with the DIR polarity and the direction-change delay of settings.yaml, auto-enable OFF, and the library is never
//    given an ENA pin;
//  * a command session: the exact bytes sent back and the ENA pin writes of ENABLE / DISABLE / ESTOP;
//  * the glue: a MOVE through the real core reaches the library as speed, acceleration and an absolute target per
//    joint, and DISABLE / ESTOP / RESET stop both joints without touching an ENA pin;
//  * the Z axis (S2): one LEDC channel for ENA, the two limit pins as inputs with an interrupt on every edge, the L298
//    levels of raise / lower / brake / coast, and the interrupt's stop (IN1 equal IN2) when the limit it drives to is hit;
//  * the gripper (S3): the servo pin is LOW at boot and gets no LEDC signal until the first GRIP, which sets the channel up,
//    loads the first pulse width and only then attaches the pin;
//  * the sensors (S4): Wire starts at the configured pins, clock and timeout after the pin levels and sends nothing at boot; the
//    scanner reads a fake ADS1115 behind the Wire stub (tools/host_main/Wire.h) one transaction per loop pass, POS reports the
//    averaged angles, and a chip that stops answering (or a reading out of range) ends in one !alarm:SENSOR_FAULT with the joints
//    decelerated (stopMove, never forceStop) and the ENA pins untouched.
//  * HOME and the heartbeat (S5): HOME Z raises Z at the slow homing duty; a full HOME sets the step counters of both joints from the
//    averaged angles (setCurrentPosition, no pulse, no ENA write); the loop enforces the heartbeat as a controlled stop.
// Built by tools/run_host_tests.sh together with the real src/main.cpp and lib/chessbot_core.
#include <unity.h>

#include <string>
#include <vector>

#include "Arduino.h"
#include "Wire.h"
#include "../../src/main.cpp"

void setUp(void) {}
void tearDown(void) {}

namespace {

using chessbot::pins::kL298Ena;
using chessbot::pins::kL298In1;
using chessbot::pins::kL298In2;
using chessbot::pins::kLimitBottom;
using chessbot::pins::kLimitTop;
using chessbot::pins::kServoPwm;
using chessbot::pins::kTb6600Ena1;
using chessbot::pins::kTb6600Ena2;

std::string w(uint8_t pin, int level) { return "write " + std::to_string(pin) + " " + std::to_string(level); }
std::string m(uint8_t pin) { return "mode " + std::to_string(pin) + " output"; }

size_t index_of(const std::vector<std::string>& log, const std::string& event) {
  for (size_t i = 0; i < log.size(); ++i) {
    if (log[i] == event) return i;
  }
  return log.size();
}

bool logged(const std::string& event) { return index_of(host_arduino::log(), event) < host_arduino::log().size(); }

// setup() runs once for the whole file: it is the one boot.
std::vector<std::string> g_boot_log;
bool g_booted = false;
// The level a normally closed switch shows: kLimitActuatedLevel when pressed (or its wire is broken), the other when not.
int level_of(bool actuated) { return (actuated == chessbot::config::kLimitActuatedLevel) ? HIGH : LOW; }
void set_switches(bool top_actuated, bool bottom_actuated) {
  host_arduino::pin_levels()[kLimitTop] = level_of(top_actuated);
  host_arduino::pin_levels()[kLimitBottom] = level_of(bottom_actuated);
}

// A healthy sensor system behind the Wire stub: Vdd 3.3 V, AS5600 #1 (alpha, A1) at r = 0.5 and AS5600 #2 (beta, A0) at r = 0.25,
// so the averaged angles are 180 and 90 degrees with k = 1 and b = 0.
void healthy_chip() {
  host_wire::Chip& chip = host_wire::chip();
  chip = host_wire::Chip();
  chip.volts[chessbot::config::kAdcChannelVdd] = 3.3;
  chip.volts[chessbot::config::kAdcChannelAlpha] = 1.65;
  chip.volts[chessbot::config::kAdcChannelBeta] = 0.825;
}

// Let time pass the way loop() would: in steps of 10 ms, with the sensor scanner stepped a few times per step (a conversion takes
// several steps). The other polls are left to the caller's loop().
void advance(uint32_t total_ms) {
  while (total_ms > 0) {
    const uint32_t step = total_ms < 10 ? total_ms : 10;
    host_arduino::clock_ms() += step;
    total_ms -= step;
    for (int i = 0; i < 4; ++i) g_processor.poll_sensors(millis());
  }
}

uint32_t g_transactions_at_boot = 0;

void boot_once() {
  if (!g_booted) {
    set_switches(false, false);  // before setup(): the carriage is somewhere in the middle
    healthy_chip();
    setup();
    g_transactions_at_boot = host_wire::transactions();
    g_booted = true;
    g_boot_log = host_arduino::log();
    // The arm rests at the top: the switch is pressed, and the loop has seen it for longer than the debounce window.
    set_switches(true, false);
    loop();
    host_arduino::clock_ms() += 20;
    loop();
    host_arduino::log().clear();
  }
}

}  // namespace

void test_the_first_calls_of_setup_are_the_pin_levels_and_serial_comes_after() {
  boot_once();
  // Six pins (two TB6600 ENA, three L298, the servo signal), each "level then output": twelve events before any Serial or
  // library call.
  const size_t pin_events = 6 * 2;
  TEST_ASSERT_TRUE(g_boot_log.size() >= pin_events);
  for (size_t i = 0; i < pin_events; ++i) {
    TEST_ASSERT_TRUE(g_boot_log[i].rfind("serial", 0) != 0);
    TEST_ASSERT_TRUE(g_boot_log[i].rfind("fas", 0) != 0);
  }
  const size_t begin = index_of(g_boot_log, "serial.begin " + std::to_string(chessbot::config::kBaudRate));
  TEST_ASSERT_TRUE(begin < g_boot_log.size());
  TEST_ASSERT_TRUE(begin >= pin_events);
}

void test_tb6600_ena_pins_are_driven_high_and_z_motor_pins_low() {
  boot_once();
  const int enabled = chessbot::config::kTb6600EnaLevelEnabled ? HIGH : LOW;
  const int z_idle = chessbot::config::kZMotorPinsBootLevel ? HIGH : LOW;
  TEST_ASSERT_EQUAL_INT(HIGH, enabled);  // SPEC 4.3: HIGH = driver enabled
  TEST_ASSERT_EQUAL_INT(LOW, z_idle);
  TEST_ASSERT_EQUAL_STRING(w(kTb6600Ena1, HIGH).c_str(), g_boot_log[0].c_str());
  TEST_ASSERT_EQUAL_STRING(m(kTb6600Ena1).c_str(), g_boot_log[1].c_str());
  TEST_ASSERT_EQUAL_STRING(w(kTb6600Ena2, HIGH).c_str(), g_boot_log[2].c_str());
  TEST_ASSERT_EQUAL_STRING(m(kTb6600Ena2).c_str(), g_boot_log[3].c_str());
  TEST_ASSERT_EQUAL_STRING(w(kL298Ena, LOW).c_str(), g_boot_log[4].c_str());
  TEST_ASSERT_EQUAL_STRING(m(kL298Ena).c_str(), g_boot_log[5].c_str());
  TEST_ASSERT_EQUAL_STRING(w(kL298In1, LOW).c_str(), g_boot_log[6].c_str());
  TEST_ASSERT_EQUAL_STRING(m(kL298In1).c_str(), g_boot_log[7].c_str());
  TEST_ASSERT_EQUAL_STRING(w(kL298In2, LOW).c_str(), g_boot_log[8].c_str());
  TEST_ASSERT_EQUAL_STRING(m(kL298In2).c_str(), g_boot_log[9].c_str());
  TEST_ASSERT_EQUAL_STRING(w(kServoPwm, LOW).c_str(), g_boot_log[10].c_str());  // the servo signal: LOW, no pulse
  TEST_ASSERT_EQUAL_STRING(m(kServoPwm).c_str(), g_boot_log[11].c_str());
}

void test_each_pin_level_is_written_before_the_pin_becomes_an_output() {
  boot_once();
  const uint8_t pins[] = {kTb6600Ena1, kTb6600Ena2, kL298Ena, kL298In1, kL298In2, kServoPwm};
  for (uint8_t pin : pins) {
    const size_t mode = index_of(g_boot_log, m(pin));
    TEST_ASSERT_TRUE(mode > 0 && mode < g_boot_log.size());
    TEST_ASSERT_TRUE(g_boot_log[mode - 1].rfind("write " + std::to_string(pin) + " ", 0) == 0);
  }
}

void test_serial_starts_at_the_configured_baud_with_the_configured_rx_buffer() {
  boot_once();
  const size_t rx = index_of(g_boot_log, "serial.rxbuf " + std::to_string(chessbot::config::kSerialRxBufferBytes));
  const size_t begin = index_of(g_boot_log, "serial.begin " + std::to_string(chessbot::config::kBaudRate));
  TEST_ASSERT_TRUE(rx < g_boot_log.size());
  TEST_ASSERT_TRUE(rx < begin);  // the buffer size must be set before begin()
}

void test_the_joint_steppers_are_connected_right_after_the_pin_levels_and_never_get_an_ena_pin() {
  boot_once();
  const std::string dir_up1 = chessbot::config::kJoint1DirHighCountsUp ? " high-counts-up" : " low-counts-up";
  const std::string dir_up2 = chessbot::config::kJoint2DirHighCountsUp ? " high-counts-up" : " low-counts-up";
  const std::string delay = " delay " + std::to_string(chessbot::config::kDirectionChangeDelayUs);
  const std::vector<std::string> expected = {
      "fas.init",
      "fas0.connect " + std::to_string(chessbot::pins::kTb6600Pul1),
      "fas0.dirpin " + std::to_string(chessbot::pins::kTb6600Dir1) + dir_up1 + delay,
      "fas0.autoenable 0",
      "fas1.connect " + std::to_string(chessbot::pins::kTb6600Pul2),
      "fas1.dirpin " + std::to_string(chessbot::pins::kTb6600Dir2) + dir_up2 + delay,
      "fas1.autoenable 0",
  };
  std::vector<std::string> library_calls;
  for (const std::string& event : g_boot_log) {
    if (event.rfind("fas", 0) == 0) library_calls.push_back(event);
  }
  TEST_ASSERT_EQUAL_INT(expected.size(), library_calls.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    TEST_ASSERT_EQUAL_STRING(expected[i].c_str(), library_calls[i].c_str());
  }
  TEST_ASSERT_TRUE(index_of(g_boot_log, "fas.init") >= 12);  // after the six pins (two events each)
  TEST_ASSERT_TRUE(index_of(g_boot_log, "fas.init") < index_of(g_boot_log, "serial.begin " + std::to_string(chessbot::config::kBaudRate)));
}

void test_nothing_is_sent_at_boot_and_only_the_known_pins_and_peripherals_are_touched() {
  boot_once();
  TEST_ASSERT_TRUE(Serial.tx.empty());
  for (const std::string& event : g_boot_log) {
    if (event.rfind("serial", 0) == 0 || event.rfind("fas", 0) == 0 || event.rfind("ledc", 0) == 0 || event.rfind("isr", 0) == 0 ||
        event.rfind("wire", 0) == 0) {
      continue;
    }
    bool known = event == "mode " + std::to_string(kLimitTop) + " input" || event == "mode " + std::to_string(kLimitBottom) + " input";
    for (uint8_t pin : {kTb6600Ena1, kTb6600Ena2, kL298Ena, kL298In1, kL298In2, kServoPwm}) {
      known = known || event.find(" " + std::to_string(pin) + " ") != std::string::npos || event == m(pin);
    }
    if (!known) TEST_FAIL_MESSAGE(event.c_str());
  }
}

void test_the_z_pwm_channel_and_the_limit_switch_interrupts_are_set_up_after_the_pin_levels_and_drive_nothing() {
  boot_once();
  const std::string channel = std::to_string(chessbot::config::kZMotorLedcChannel);
  const size_t setup_event = index_of(g_boot_log, "ledc.setup " + channel + " " + std::to_string(chessbot::config::kZMotorPwmHz) + " " +
                                                      std::to_string(chessbot::config::kZMotorPwmResolutionBits));
  const size_t attach = index_of(g_boot_log, "ledc.attach " + std::to_string(kL298Ena) + " " + channel);
  TEST_ASSERT_TRUE(setup_event < g_boot_log.size());
  TEST_ASSERT_TRUE(attach == setup_event + 1);  // the pin is handed to LEDC right after the channel is configured
  TEST_ASSERT_TRUE(setup_event >= 12);          // after the six pin levels (two events each)
  TEST_ASSERT_TRUE(setup_event > index_of(g_boot_log, "fas.init"));
  // No duty is written at boot: a duty of 0 keeps ENA LOW, so Z cannot move before a command.
  TEST_ASSERT_TRUE(index_of(g_boot_log, "ledc.write " + channel + " 0") == g_boot_log.size());
  for (const std::string& event : g_boot_log) TEST_ASSERT_TRUE(event.rfind("ledc.write", 0) != 0);
  // Both limit pins are inputs with an interrupt on every edge (CHANGE), attached after the input mode is set.
  for (uint8_t pin : {kLimitTop, kLimitBottom}) {
    const size_t mode = index_of(g_boot_log, "mode " + std::to_string(pin) + " input");
    const size_t isr = index_of(g_boot_log, "isr " + std::to_string(pin) + " " + std::to_string(CHANGE));
    TEST_ASSERT_TRUE(mode < isr && isr < g_boot_log.size());
  }
  // The Z servo-free LEDC timer rule: channel c uses timer (c / 2) % 4, and the servo's channel (2) must not share it.
  TEST_ASSERT_TRUE((chessbot::config::kZMotorLedcChannel / 2) % 4 != (chessbot::config::kServoLedcChannel / 2) % 4);
  // The Z pins stay LOW after the boot levels: nothing writes them again before a command.
  for (size_t i = 12; i < g_boot_log.size(); ++i) {
    for (uint8_t pin : {kL298Ena, kL298In1, kL298In2}) TEST_ASSERT_TRUE(g_boot_log[i].rfind("write " + std::to_string(pin) + " ", 0) != 0);
  }
}

// SPEC 10.2: the servo gets no pulse before the first GRIP. At boot only the pin is driven LOW; no LEDC call names the
// servo channel, and the servo pin is not attached to LEDC.
void test_the_servo_gets_no_pulse_at_boot_and_its_pin_is_not_attached_to_ledc() {
  boot_once();
  const std::string channel = std::to_string(chessbot::config::kServoLedcChannel);
  for (const std::string& event : g_boot_log) {
    TEST_ASSERT_TRUE(event.rfind("ledc.setup " + channel + " ", 0) != 0);
    TEST_ASSERT_TRUE(event.rfind("ledc.write " + channel + " ", 0) != 0);
    TEST_ASSERT_TRUE(event.rfind("ledc.attach " + std::to_string(kServoPwm) + " ", 0) != 0);
  }
  TEST_ASSERT_TRUE(!g_servo_started);
  TEST_ASSERT_EQUAL_INT(LOW, host_arduino::pin_levels()[kServoPwm]);
}

void test_a_session_gets_the_exact_replies() {
  boot_once();
  host_arduino::log().clear();
  Serial.tx.clear();
  Serial.type("INFO\nPING\r\nENABLE\nDISABLE\nENABLE\nESTOP\nMOVE A=100 B=50 F=10\nENABLE\nDISABLE\nESTOP\nPING\nRESET\nENABLE\nFOO\nPING x\nPOS\n\n   \n");
  loop();
  const std::string expected =
      std::string("INFO FW=") + chessbot::config::kFirmwareVersion + " PROTO=" + std::to_string(chessbot::protocol::kProtocolVersion) + "\n"
      "ok\n"          // INFO
      "ok\n"          // PING
      "ok\n"          // ENABLE
      "ok\n"          // DISABLE
      "ok\n"          // ENABLE
      "!alarm:ESTOP\n"
      "error:5\n"     // MOVE in ESTOP
      "error:5\n"     // ENABLE in ESTOP
      "ok\n"          // DISABLE in ESTOP
      "!alarm:ESTOP\n"  // a repeated ESTOP in ESTOP: accepted, answered again
      "ok\n"          // PING in ESTOP
      "ok\n"          // RESET
      "ok\n"          // ENABLE after RESET
      "error:1\n"     // FOO
      "error:2\n"     // PING x
      "POS A=0 B=0 SA=0 SB=0 NA=0 NB=0 Z=TOP\n"
      "ok\n";         // POS
  TEST_ASSERT_EQUAL_STRING(expected.c_str(), Serial.tx.c_str());
  TEST_ASSERT_TRUE(Serial.tx.find('\r') == std::string::npos);  // LF only
}

void test_the_ena_pins_follow_enable_and_disable_and_estop_never_touches_them() {
  boot_once();
  host_arduino::log().clear();
  Serial.type("DISABLE\n");
  loop();
  // The joint pulses stop first (SPEC 5.1, "DISABLE rules"), then both ENA pins go to the disabled level.
  const std::vector<std::string>& disable_log = host_arduino::log();
  TEST_ASSERT_EQUAL_INT(6, disable_log.size());
  TEST_ASSERT_EQUAL_STRING("fas0.forcestop", disable_log.at(0).c_str());
  TEST_ASSERT_EQUAL_STRING("fas1.forcestop", disable_log.at(1).c_str());
  TEST_ASSERT_EQUAL_STRING(w(kTb6600Ena1, LOW).c_str(), disable_log.at(2).c_str());
  TEST_ASSERT_EQUAL_STRING(w(kTb6600Ena2, LOW).c_str(), disable_log.at(4).c_str());
  host_arduino::log().clear();
  Serial.type("ENABLE\n");
  loop();
  TEST_ASSERT_EQUAL_STRING(w(kTb6600Ena1, HIGH).c_str(), host_arduino::log().at(0).c_str());
  TEST_ASSERT_EQUAL_STRING(w(kTb6600Ena2, HIGH).c_str(), host_arduino::log().at(2).c_str());
  host_arduino::log().clear();
  Serial.type("ESTOP\n");
  loop();
  for (const std::string& event : host_arduino::log()) {
    TEST_ASSERT_TRUE(event.find(" " + std::to_string(kTb6600Ena1) + " ") == std::string::npos);
    TEST_ASSERT_TRUE(event.find(" " + std::to_string(kTb6600Ena2) + " ") == std::string::npos);
  }
  Serial.type("RESET\n");
  loop();
}

void test_in_an_estop_disable_drives_the_ena_pins_low_and_enable_does_not_touch_them() {
  boot_once();
  Serial.type("ENABLE\nESTOP\n");  // a known start: drivers enabled, in an ESTOP
  loop();
  host_arduino::log().clear();
  Serial.tx.clear();
  Serial.type("ENABLE\n");  // refused: error:5 and not one pin write
  loop();
  TEST_ASSERT_EQUAL_STRING("error:5\n", Serial.tx.c_str());
  TEST_ASSERT_TRUE(host_arduino::log().empty());
  Serial.tx.clear();
  Serial.type("DISABLE\n");  // accepted in an ESTOP: both ENA pins LOW
  loop();
  TEST_ASSERT_EQUAL_STRING("ok\n", Serial.tx.c_str());
  TEST_ASSERT_EQUAL_STRING("fas0.forcestop", host_arduino::log().at(0).c_str());  // pulses first
  TEST_ASSERT_EQUAL_STRING(w(kTb6600Ena1, LOW).c_str(), host_arduino::log().at(2).c_str());
  TEST_ASSERT_EQUAL_STRING(w(kTb6600Ena2, LOW).c_str(), host_arduino::log().at(4).c_str());
  host_arduino::log().clear();
  Serial.tx.clear();
  Serial.type("ESTOP\n");  // repeated: the alarm again and no pin write, the drivers stay disabled
  loop();
  TEST_ASSERT_EQUAL_STRING("!alarm:ESTOP\n", Serial.tx.c_str());
  for (const std::string& event : host_arduino::log()) {
    TEST_ASSERT_TRUE(event.find(" " + std::to_string(kTb6600Ena1) + " ") == std::string::npos);
    TEST_ASSERT_TRUE(event.find(" " + std::to_string(kTb6600Ena2) + " ") == std::string::npos);
  }
  host_arduino::log().clear();
  Serial.tx.clear();
  Serial.type("RESET\nENABLE\n");  // ENABLE works again after RESET, and leaves the device enabled for later tests
  loop();
  TEST_ASSERT_EQUAL_STRING("ok\nok\n", Serial.tx.c_str());
  TEST_ASSERT_TRUE(index_of(host_arduino::log(), w(kTb6600Ena1, HIGH)) < host_arduino::log().size());
  TEST_ASSERT_TRUE(index_of(host_arduino::log(), w(kTb6600Ena2, HIGH)) < host_arduino::log().size());
}

void test_an_overlong_line_gets_one_error_1_and_the_next_line_still_works() {
  boot_once();
  Serial.tx.clear();
  Serial.type(std::string(chessbot::config::kMaxLineBytes + 10, 'X') + "\nPING\n");
  loop();
  TEST_ASSERT_EQUAL_STRING("error:1\nok\n", Serial.tx.c_str());
}

void test_a_line_split_across_loop_calls_is_reassembled() {
  boot_once();
  Serial.tx.clear();
  Serial.type("PI");
  loop();
  TEST_ASSERT_TRUE(Serial.tx.empty());
  Serial.type("NG\n");
  loop();
  TEST_ASSERT_EQUAL_STRING("ok\n", Serial.tx.c_str());
}

// S5: the loop enforces the heartbeat. PING arms it; a silent PC is one !alarm:HB_TIMEOUT and a CONTROLLED stop: both joints are asked
// to decelerate (stopMove, never forceStop), no ENA pin is written, and the device keeps answering.
void test_the_loop_enforces_the_heartbeat_as_a_controlled_stop_that_leaves_the_ena_pins_alone() {
  boot_once();
  Serial.type("RESET\nENABLE\nPING\n");
  loop();
  Serial.tx.clear();
  host_arduino::log().clear();
  advance(chessbot::config::kHeartbeatTimeoutMs - 100);
  loop();
  TEST_ASSERT_TRUE(Serial.tx.empty());  // the PC is late, not yet silent
  advance(200);
  loop();
  TEST_ASSERT_EQUAL_STRING("!alarm:HB_TIMEOUT\n", Serial.tx.c_str());
  TEST_ASSERT_TRUE(logged("fas0.stopmove") && logged("fas1.stopmove"));
  TEST_ASSERT_TRUE(!logged("fas0.forcestop") && !logged("fas1.forcestop"));
  for (const std::string& event : host_arduino::log()) {
    TEST_ASSERT_TRUE(event.rfind("write " + std::to_string(kTb6600Ena1) + " ", 0) != 0);  // the drivers stay enabled
    TEST_ASSERT_TRUE(event.rfind("write " + std::to_string(kTb6600Ena2) + " ", 0) != 0);
  }
  TEST_ASSERT_TRUE(g_processor.state().drivers_enabled() && !g_processor.state().estop() && !g_processor.state().homed());
  Serial.tx.clear();
  advance(10u * chessbot::config::kHeartbeatTimeoutMs);
  loop();
  TEST_ASSERT_TRUE(Serial.tx.empty());  // once, not on every pass
  Serial.type("POS\n");
  loop();
  TEST_ASSERT_TRUE(Serial.tx.rfind("POS ", 0) == 0);  // the device waits for the PC and still answers
  Serial.tx.clear();
  Serial.type("RESET\n");
  loop();
  Serial.tx.clear();
}

// The driver rules of the phase 4a follow-up through the real main.cpp, the real core and the real BoardHardware: the
// exact replies of MOVE and HOME while the drivers are disabled / enabled, and that a refusal writes no pin.
void test_the_driver_gates_answer_through_main_and_write_no_pin() {
  boot_once();
  Serial.type("ENABLE\nRESET\n");  // a known start: drivers enabled, no ESTOP
  loop();
  Serial.tx.clear();
  Serial.type("MOVE A=100 B=50 F=10\nHOME Z\nDISABLE\n");
  loop();
  // enabled and not homed: MOVE is error:4; HOME Z passes the gates and, with Z at TOP, is finished at once (the other HOME forms
  // are run through main in test_a_full_home_...)
  TEST_ASSERT_EQUAL_STRING("error:4\nok\ndone\nok\n", Serial.tx.c_str());
  host_arduino::log().clear();
  Serial.tx.clear();
  Serial.type("MOVE A=100 B=50 F=10\nHOME\nHOME AB\nHOME Z AB\nMOVE A=1\nFOO\n");
  loop();
  // disabled: error:6 for MOVE and for a HOME that moves the joints; parse errors come first
  TEST_ASSERT_EQUAL_STRING("error:6\nerror:6\nerror:6\nerror:6\nerror:2\nerror:1\n", Serial.tx.c_str());
  TEST_ASSERT_TRUE(host_arduino::log().empty());  // no refusal touched a pin, and HOME did not enable the drivers
  Serial.tx.clear();
  Serial.type("HOME Z\n");  // needs no joint driver: it runs with the drivers disabled, and still does not enable them
  loop();
  TEST_ASSERT_EQUAL_STRING("ok\ndone\n", Serial.tx.c_str());
  TEST_ASSERT_TRUE(!logged(w(kTb6600Ena1, HIGH)) && !logged(w(kTb6600Ena2, HIGH)));
  Serial.tx.clear();
  Serial.tx.clear();
  Serial.type("ESTOP\nMOVE A=100 B=50 F=10\nHOME\nHOME Z\n");
  loop();
  TEST_ASSERT_EQUAL_STRING("!alarm:ESTOP\nerror:5\nerror:5\nerror:5\n", Serial.tx.c_str());  // 5 comes before 6
  Serial.type("RESET\nENABLE\n");  // leave the device enabled for later tests
  loop();
}

// ---- the glue: BoardHardware and the library ------------------------------------------------------------------

namespace {

// A second processor on the REAL BoardHardware, with the bench setting on (the project's default is off, and without
// a HOME no MOVE could ever be accepted through the real g_processor).
chessbot::MotionConfig bench_motion() {
  chessbot::MotionConfig config = chessbot::MotionConfig::from_project();
  config.bench_move_without_homing = true;
  return config;
}

struct GlueBench {
  SerialSink sink;
  chessbot::CommandProcessor processor;
  GlueBench() : processor(&sink, &g_hardware, bench_motion()) {
    processor.poll_z(1000);  // the top switch is pressed (boot_once): after the debounce window Z reads TOP
    processor.poll_z(1020);
    host_fas::state() = host_fas::State();
    host_arduino::log().clear();
    Serial.tx.clear();
  }
  std::string send(const char* line) {
    Serial.tx.clear();
    processor.handle_line(line, 0);
    return Serial.tx;
  }
};


}  // namespace

void test_a_move_reaches_the_library_as_speed_acceleration_and_an_absolute_target_per_joint() {
  boot_once();
  GlueBench bench;
  TEST_ASSERT_EQUAL_STRING("ok\n", bench.send("MOVE A=90 B=45 F=20").c_str());
  TEST_ASSERT_TRUE(host_arduino::log().empty());  // the line only queues; the main loop starts it
  bench.processor.poll_motion();
  const chessbot::MotionConfig config = bench_motion();
  const long target_a = lround(90.0 * config.steps_per_degree());
  const long target_b = lround(45.0 * config.steps_per_degree());
  TEST_ASSERT_TRUE(logged("fas0.moveto " + std::to_string(target_a)));
  TEST_ASSERT_TRUE(logged("fas1.moveto " + std::to_string(target_b)));
  TEST_ASSERT_TRUE(host_fas::state().speed_hz[0] > host_fas::state().speed_hz[1]);  // beta has the shorter way: slower
  TEST_ASSERT_TRUE(host_fas::state().acceleration[0] > 0 && host_fas::state().acceleration[1] > 0);
  TEST_ASSERT_TRUE(g_hardware.joints_running());
  // The library calls come in the order speed, acceleration, moveTo for each joint (moveTo uses the other two).
  const size_t speed0 = index_of(host_arduino::log(), "fas0.speed " + std::to_string(host_fas::state().speed_hz[0]));
  const size_t accel0 = index_of(host_arduino::log(), "fas0.accel " + std::to_string(host_fas::state().acceleration[0]));
  const size_t move0 = index_of(host_arduino::log(), "fas0.moveto " + std::to_string(target_a));
  TEST_ASSERT_TRUE(speed0 < accel0 && accel0 < move0);
  host_fas::finish();
  bench.processor.poll_motion();
  TEST_ASSERT_EQUAL_STRING("POS A=90 B=45 SA=0 SB=0 NA=800 NB=400 Z=TOP\nok\n", bench.send("POS").c_str());
  host_fas::state() = host_fas::State();  // leave the positions at zero for the other tests
}

void test_wait_answers_done_through_the_real_hardware_once_the_joints_arrived() {
  boot_once();
  GlueBench bench;
  bench.send("MOVE A=90 B=45 F=20");
  TEST_ASSERT_EQUAL_STRING("ok\n", bench.send("WAIT").c_str());
  bench.processor.poll_motion();
  Serial.tx.clear();
  bench.processor.poll_motion();
  TEST_ASSERT_TRUE(Serial.tx.empty());  // still running
  host_fas::finish();
  bench.processor.poll_motion();
  TEST_ASSERT_EQUAL_STRING("done\n", Serial.tx.c_str());
  host_fas::state() = host_fas::State();
}

void test_disable_estop_and_reset_stop_both_joints_and_never_touch_an_ena_pin_except_disable() {
  boot_once();
  const char* lines[] = {"DISABLE", "ESTOP", "RESET"};
  for (const char* line : lines) {
    GlueBench bench;
    bench.send("MOVE A=90 B=45 F=20");
    bench.processor.poll_motion();
    host_arduino::log().clear();
    bench.send(line);
    TEST_ASSERT_TRUE(logged("fas0.forcestop"));
    TEST_ASSERT_TRUE(logged("fas1.forcestop"));
    TEST_ASSERT_TRUE(!g_hardware.joints_running());
    const bool ena_written = logged(w(kTb6600Ena1, LOW)) || logged(w(kTb6600Ena1, HIGH));
    TEST_ASSERT_EQUAL_INT(std::string(line) == "DISABLE", ena_written);
    bench.send("RESET");
    bench.send("ENABLE");  // leave the device enabled for later tests
    host_fas::state() = host_fas::State();
  }
}

void test_a_move_the_library_refuses_is_an_estop_and_both_joints_are_stopped() {
  boot_once();
  GlueBench bench;
  host_fas::state().refuse_moves = true;
  bench.send("MOVE A=90 B=45 F=20");
  Serial.tx.clear();
  bench.processor.poll_motion();
  TEST_ASSERT_EQUAL_STRING("!alarm:ESTOP\n", Serial.tx.c_str());
  TEST_ASSERT_TRUE(logged("fas0.forcestop") && logged("fas1.forcestop"));
  TEST_ASSERT_TRUE(!g_hardware.joints_running());
  bench.send("RESET");
  host_fas::state() = host_fas::State();
}

void test_the_main_loop_polls_the_motion_queue() {
  boot_once();
  // g_processor itself cannot be given a MOVE (not homed, bench setting off), but its loop must still reach poll_motion:
  // a WAIT on an empty queue is answered at once by the line handler, never by the loop, so nothing extra is sent.
  Serial.tx.clear();
  Serial.type("WAIT\n");
  loop();
  TEST_ASSERT_EQUAL_STRING("ok\ndone\n", Serial.tx.c_str());
}

// ---- the Z glue ---------------------------------------------------------------------------------------------------------

namespace {
std::string ledc(uint32_t duty) { return "ledc.write " + std::to_string(chessbot::config::kZMotorLedcChannel) + " " + std::to_string(duty); }
// Leave the board as boot_once() found it for the next test: Z braked or not, the arm at the top, the log empty.
void rest_at_top(GlueBench& bench) {
  bench.send("RESET");
  bench.send("ENABLE");
  set_switches(true, false);
  bench.processor.poll_z(5000);
  bench.processor.poll_z(5020);
  host_arduino::log().clear();
}
}  // namespace

void test_zdown_sets_the_l298_levels_and_the_duty_and_the_bottom_switch_brakes_with_ena_fully_on() {
  boot_once();
  GlueBench bench;
  TEST_ASSERT_EQUAL_STRING("ok\n", bench.send("ZDOWN").c_str());
  // IN2 = lower. The duty is 0 while the direction pins change, then the start duty (40 % of the 8-bit scale).
  const std::vector<std::string> expected = {ledc(0), w(kL298In1, LOW), w(kL298In2, HIGH),
                                             ledc(chessbot::z_duty_to_ticks(chessbot::config::kZDutyStartPercent, chessbot::config::kZMotorPwmResolutionBits))};
  TEST_ASSERT_EQUAL_INT(expected.size(), host_arduino::log().size());
  for (size_t i = 0; i < expected.size(); ++i) TEST_ASSERT_EQUAL_STRING(expected[i].c_str(), host_arduino::log().at(i).c_str());
  host_arduino::log().clear();
  set_switches(false, false);  // the carriage leaves the top switch
  bench.processor.poll_z(1100);
  bench.processor.poll_z(1200);
  TEST_ASSERT_TRUE(!logged(w(kL298In1, HIGH)) && !logged(w(kL298In2, LOW)));  // a ramp step touches the duty only
  set_switches(false, true);  // it reaches the bottom switch
  host_arduino::log().clear();
  Serial.tx.clear();
  bench.processor.poll_z(1300);
  // Brake: IN1 equal IN2 (both LOW) and ENA fully on.
  TEST_ASSERT_TRUE(logged(w(kL298In1, LOW)) && logged(w(kL298In2, LOW)));
  TEST_ASSERT_TRUE(logged(ledc((1UL << chessbot::config::kZMotorPwmResolutionBits) - 1)));
  bench.processor.poll_z(1320);
  TEST_ASSERT_EQUAL_STRING("done\n", Serial.tx.c_str());
  rest_at_top(bench);
}

void test_zup_drives_in1_high() {
  boot_once();
  set_switches(false, true);  // start from the bottom
  GlueBench bench;
  bench.processor.poll_z(2000);
  bench.processor.poll_z(2020);
  host_arduino::log().clear();
  TEST_ASSERT_EQUAL_STRING("ok\n", bench.send("ZUP").c_str());
  TEST_ASSERT_TRUE(logged(w(kL298In1, HIGH)) && logged(w(kL298In2, LOW)));  // IN1 = raise
  rest_at_top(bench);
}

void test_estop_and_reset_brake_z_through_the_pins_and_disable_leaves_z_alone() {
  boot_once();
  for (const char* line : {"ESTOP", "RESET", "ZSTOP"}) {
    GlueBench bench;
    bench.send("ZDOWN");
    set_switches(false, false);
    bench.processor.poll_z(1100);
    host_arduino::log().clear();
    bench.send(line);
    TEST_ASSERT_TRUE(logged(w(kL298In1, LOW)) && logged(w(kL298In2, LOW)));
    TEST_ASSERT_TRUE(logged(ledc((1UL << chessbot::config::kZMotorPwmResolutionBits) - 1)));
    rest_at_top(bench);
  }
  GlueBench bench;
  bench.send("ZDOWN");
  set_switches(false, false);
  bench.processor.poll_z(1100);
  host_arduino::log().clear();
  bench.send("DISABLE");
  TEST_ASSERT_TRUE(!logged(w(kL298In1, LOW)) && !logged(w(kL298In2, LOW)) && !logged(w(kL298In2, HIGH)));
  for (const std::string& event : host_arduino::log()) TEST_ASSERT_TRUE(event.rfind("ledc", 0) != 0);
  rest_at_top(bench);
}

void test_the_limit_switch_interrupt_makes_in1_equal_in2_only_for_the_limit_the_motor_drives_to() {
  boot_once();
  GlueBench bench;
  void (*isr_top)() = host_arduino::isr_table().at(kLimitTop);
  void (*isr_bottom)() = host_arduino::isr_table().at(kLimitBottom);
  TEST_ASSERT_TRUE(isr_top == isr_bottom);  // one handler for both edges
  // Lowering: the bottom switch stops the motor, the top switch letting go does not.
  bench.send("ZDOWN");
  set_switches(false, false);
  host_arduino::log().clear();
  isr_top();  // the top switch released: normal
  TEST_ASSERT_TRUE(host_arduino::log().empty());
  set_switches(false, true);
  isr_bottom();
  TEST_ASSERT_EQUAL_INT(2, host_arduino::log().size());  // nothing but the two direction pins: no LEDC, no Serial
  TEST_ASSERT_EQUAL_STRING(w(kL298In1, LOW).c_str(), host_arduino::log().at(0).c_str());
  TEST_ASSERT_EQUAL_STRING(w(kL298In2, LOW).c_str(), host_arduino::log().at(1).c_str());
  rest_at_top(bench);
  // Raising: the top switch stops it, the bottom one does not.
  set_switches(false, true);
  GlueBench from_bottom;
  from_bottom.processor.poll_z(6000);
  from_bottom.processor.poll_z(6020);
  from_bottom.send("ZUP");
  host_arduino::log().clear();
  set_switches(false, false);
  isr_bottom();
  TEST_ASSERT_TRUE(host_arduino::log().empty());
  set_switches(true, false);
  isr_top();
  TEST_ASSERT_EQUAL_INT(2, host_arduino::log().size());
  rest_at_top(from_bottom);
  // Not driven (braked or coasting): the interrupt does nothing, whatever the switches say.
  host_arduino::log().clear();
  set_switches(true, true);
  isr_top();
  TEST_ASSERT_TRUE(host_arduino::log().empty());
  set_switches(true, false);
}

void test_the_loop_polls_z_and_sends_done_and_the_alarms() {
  boot_once();
  Serial.tx.clear();
  Serial.type("ZDOWN\n");
  loop();
  TEST_ASSERT_EQUAL_STRING("ok\n", Serial.tx.c_str());
  Serial.tx.clear();
  set_switches(false, false);
  host_arduino::clock_ms() += 100;
  loop();
  set_switches(false, true);
  host_arduino::clock_ms() += 20;
  loop();
  host_arduino::clock_ms() += 20;
  loop();
  TEST_ASSERT_EQUAL_STRING("done\n", Serial.tx.c_str());
  Serial.tx.clear();
  Serial.type("ZUP\n");
  loop();
  set_switches(false, false);
  host_arduino::clock_ms() += 100;
  loop();
  set_switches(true, false);
  host_arduino::clock_ms() += 20;
  loop();
  host_arduino::clock_ms() += 20;
  loop();
  TEST_ASSERT_EQUAL_STRING("ok\ndone\n", Serial.tx.c_str());
  // A Z move that never arrives times out (the clock is the board's millis()).
  Serial.tx.clear();
  Serial.type("ZDOWN\n");
  loop();
  set_switches(false, false);
  advance(chessbot::config::kZFullTravelMs);
  loop();
  Serial.tx.clear();
  advance(static_cast<uint32_t>(chessbot::config::kZFullTravelMs * chessbot::config::kZTimeoutFactor));
  loop();
  TEST_ASSERT_EQUAL_STRING("!alarm:Z_TIMEOUT\n", Serial.tx.c_str());
  Serial.type("RESET\n");
  set_switches(true, false);
  loop();
  host_arduino::clock_ms() += 40;
  loop();
  Serial.tx.clear();
}

// ---- the gripper (S3) -------------------------------------------------------------------------------------------

namespace {
std::vector<std::string> servo_events() {
  std::vector<std::string> found;
  const std::string channel = std::to_string(chessbot::config::kServoLedcChannel);
  for (const std::string& event : host_arduino::log()) {
    if (event.rfind("ledc.setup " + channel + " ", 0) == 0 || event.rfind("ledc.write " + channel + " ", 0) == 0 ||
        event.rfind("ledc.attach " + std::to_string(kServoPwm) + " ", 0) == 0) {
      found.push_back(event);
    }
  }
  return found;
}
}  // namespace

void test_the_first_grip_sets_the_channel_up_loads_the_pulse_and_only_then_attaches_the_pin() {
  boot_once();
  Serial.type("ENABLE\nRESET\n");
  loop();
  host_arduino::log().clear();
  Serial.tx.clear();
  Serial.type("GRIP S=90\n");
  loop();
  TEST_ASSERT_EQUAL_STRING("ok\n", Serial.tx.c_str());
  const std::string channel = std::to_string(chessbot::config::kServoLedcChannel);
  const chessbot::ServoConfig servo = chessbot::ServoConfig::from_project();
  const std::vector<std::string> expected = {
      "ledc.setup " + channel + " " + std::to_string(chessbot::config::kServoPwmHz) + " " +
          std::to_string(chessbot::config::kServoPwmResolutionBits),
      "ledc.write " + channel + " " + std::to_string(servo.duty_ticks(90.0)),
      "ledc.attach " + std::to_string(kServoPwm) + " " + channel,
  };
  const std::vector<std::string> events = servo_events();
  TEST_ASSERT_EQUAL_INT(expected.size(), events.size());
  for (size_t i = 0; i < expected.size(); ++i) TEST_ASSERT_EQUAL_STRING(expected[i].c_str(), events[i].c_str());
  TEST_ASSERT_TRUE(g_servo_started);
  // The servo never shares a channel or a timer with the Z motor, and nothing about the Z axis or the joints changed.
  for (const std::string& event : host_arduino::log()) {
    TEST_ASSERT_TRUE(event.rfind("ledc.write " + std::to_string(chessbot::config::kZMotorLedcChannel) + " ", 0) != 0);
    TEST_ASSERT_TRUE(event.rfind("fas", 0) != 0);
  }
}

void test_a_later_grip_only_changes_the_duty_and_an_out_of_range_grip_touches_nothing() {
  boot_once();
  host_arduino::log().clear();
  Serial.tx.clear();
  Serial.type("GRIP S=45\n");
  loop();
  const std::string channel = std::to_string(chessbot::config::kServoLedcChannel);
  const chessbot::ServoConfig servo = chessbot::ServoConfig::from_project();
  std::vector<std::string> events = servo_events();
  TEST_ASSERT_EQUAL_INT(1, events.size());
  TEST_ASSERT_EQUAL_STRING(("ledc.write " + channel + " " + std::to_string(servo.duty_ticks(45.0))).c_str(), events[0].c_str());
  // Out of range (the protocol range is 0 to 180, the servo range is a setting inside it): error:2, no pulse change.
  host_arduino::log().clear();
  Serial.tx.clear();
  Serial.type("GRIP S=181\nGRIP S=-1\nGRIP\nGRIP S=abc\n");
  loop();
  TEST_ASSERT_EQUAL_STRING("error:2\nerror:2\nerror:2\nerror:2\n", Serial.tx.c_str());
  TEST_ASSERT_TRUE(servo_events().empty());
}

void test_grip_needs_neither_drivers_nor_homing_and_is_refused_in_an_estop() {
  boot_once();
  Serial.type("DISABLE\n");  // drivers off and not homed: the gripper is not a joint
  loop();
  host_arduino::log().clear();
  Serial.tx.clear();
  Serial.type("GRIP S=10\n");
  loop();
  TEST_ASSERT_EQUAL_STRING("ok\n", Serial.tx.c_str());
  TEST_ASSERT_EQUAL_INT(1, servo_events().size());
  Serial.tx.clear();
  Serial.type("ESTOP\n");
  loop();
  host_arduino::log().clear();
  Serial.tx.clear();
  Serial.type("GRIP S=20\n");
  loop();
  TEST_ASSERT_EQUAL_STRING("error:5\n", Serial.tx.c_str());
  TEST_ASSERT_TRUE(servo_events().empty());
  Serial.tx.clear();
  Serial.type("RESET\nENABLE\n");  // leave the device enabled for later tests
  loop();
}

// ---- the sensors (S4) ---------------------------------------------------------------------------------------------

namespace {
// Run the main loop for ``ms`` milliseconds, one pass per millisecond (the scanner does one step per pass).
void run_loop_for(uint32_t ms) {
  for (uint32_t i = 0; i < ms; ++i) {
    host_arduino::clock_ms() += 1;
    loop();
  }
}
}  // namespace

void test_the_i2c_bus_starts_after_the_pin_levels_with_the_configured_pins_clock_and_timeout_and_boot_sends_nothing_to_the_chip() {
  boot_once();
  const std::string begin = "wire.begin " + std::to_string(chessbot::pins::kI2cSda) + " " + std::to_string(chessbot::pins::kI2cScl) + " " +
                            std::to_string(chessbot::config::kI2cClockHz);
  const std::string timeout = "wire.timeout " + std::to_string(chessbot::config::kI2cTimeoutMs);
  TEST_ASSERT_TRUE(index_of(g_boot_log, begin) < g_boot_log.size());
  TEST_ASSERT_TRUE(index_of(g_boot_log, begin) > index_of(g_boot_log, "fas.init"));  // after the 12 pin events and the steppers
  TEST_ASSERT_EQUAL_INT(index_of(g_boot_log, begin) + 1, index_of(g_boot_log, timeout));
  TEST_ASSERT_TRUE(index_of(g_boot_log, begin) < index_of(g_boot_log, "serial.begin " + std::to_string(chessbot::config::kBaudRate)));
  TEST_ASSERT_EQUAL_UINT32(0, g_transactions_at_boot);  // setup() talks to no chip: the scanner does it, from loop()
}

void test_the_scanner_does_at_most_one_register_access_per_loop_pass_and_pos_reports_the_averaged_angles() {
  boot_once();
  healthy_chip();
  Serial.type("RESET\nENABLE\n");
  loop();
  for (uint32_t i = 0; i < 700; ++i) {
    host_arduino::clock_ms() += 1;
    const uint32_t before = host_wire::register_accesses();
    loop();
    TEST_ASSERT_TRUE(host_wire::register_accesses() - before <= 1);  // one register write or one register read per pass
  }
  Serial.tx.clear();
  Serial.type("POS\n");
  loop();
  const std::string reply = Serial.tx;
  TEST_ASSERT_TRUE(reply.find("SA=180 SB=90 ") != std::string::npos);  // alpha r = 0.5, beta r = 0.25, k = 1, b = 0
  TEST_ASSERT_TRUE(reply.find("!alarm") == std::string::npos);
}

void test_a_chip_that_stops_answering_is_one_sensor_fault_and_reset_brings_the_sensors_back() {
  boot_once();
  healthy_chip();
  Serial.type("RESET\n");
  loop();
  run_loop_for(700);  // a reading exists
  Serial.tx.clear();
  host_wire::chip().present = false;  // the ADS1115 is unplugged
  run_loop_for(chessbot::config::kSensorNoAnswerMs - 100);
  TEST_ASSERT_TRUE(Serial.tx.empty());  // not yet: the chip may be slow
  run_loop_for(300);
  TEST_ASSERT_EQUAL_STRING("!alarm:SENSOR_FAULT\n", Serial.tx.c_str());
  Serial.tx.clear();
  run_loop_for(2000);
  TEST_ASSERT_TRUE(Serial.tx.empty());  // reported once, not repeated
  Serial.type("POS\n");
  loop();
  TEST_ASSERT_TRUE(Serial.tx.find("SA=0 SB=0 ") != std::string::npos);  // no reading while faulty
  Serial.tx.clear();
  healthy_chip();
  Serial.type("RESET\n");
  loop();
  TEST_ASSERT_EQUAL_STRING("ok\n", Serial.tx.c_str());
  Serial.tx.clear();
  run_loop_for(700);
  TEST_ASSERT_TRUE(Serial.tx.empty());
  Serial.type("POS\n");
  loop();
  TEST_ASSERT_TRUE(Serial.tx.find("SA=180 SB=90 ") != std::string::npos);
}

void test_a_reading_out_of_range_or_a_low_vdd_is_a_sensor_fault() {
  boot_once();
  healthy_chip();
  Serial.type("RESET\n");
  loop();
  run_loop_for(100);
  Serial.tx.clear();
  host_wire::chip().volts[chessbot::config::kAdcChannelAlpha] = 0.0;  // r = 0: a cut wire or a missing magnet
  run_loop_for(200);
  TEST_ASSERT_EQUAL_STRING("!alarm:SENSOR_FAULT\n", Serial.tx.c_str());
  healthy_chip();
  Serial.type("RESET\n");
  loop();
  Serial.tx.clear();
  run_loop_for(100);
  host_wire::chip().volts[chessbot::config::kAdcChannelVdd] = 1.0;  // the supply collapsed: r means nothing
  run_loop_for(200);
  TEST_ASSERT_EQUAL_STRING("!alarm:SENSOR_FAULT\n", Serial.tx.c_str());
  healthy_chip();
  Serial.type("RESET\nENABLE\n");
  loop();
  Serial.tx.clear();
}

void test_a_sensor_fault_decelerates_the_joints_never_forces_them_and_leaves_the_ena_pins_alone() {
  boot_once();
  healthy_chip();
  GlueBench bench;
  uint32_t now = 2000;
  for (int i = 0; i < 50; ++i) bench.processor.poll_sensors(now += 10);  // the scanner is running
  TEST_ASSERT_EQUAL_STRING("ok\n", bench.send("MOVE A=90 B=45 F=20").c_str());
  bench.processor.poll_motion();
  TEST_ASSERT_TRUE(g_hardware.joints_running());
  host_arduino::log().clear();
  Serial.tx.clear();
  host_wire::chip().present = false;
  for (int i = 0; i < 200; ++i) bench.processor.poll_sensors(now += 10);  // 2 s: far beyond no_answer_fault_ms
  TEST_ASSERT_EQUAL_STRING("!alarm:SENSOR_FAULT\n", Serial.tx.c_str());
  TEST_ASSERT_TRUE(logged("fas0.stopmove") && logged("fas1.stopmove"));
  TEST_ASSERT_TRUE(!logged("fas0.forcestop") && !logged("fas1.forcestop"));
  for (const std::string& event : host_arduino::log()) {
    TEST_ASSERT_TRUE(event.rfind("write " + std::to_string(kTb6600Ena1) + " ", 0) != 0);  // the drivers stay enabled
    TEST_ASSERT_TRUE(event.rfind("write " + std::to_string(kTb6600Ena2) + " ", 0) != 0);
  }
  TEST_ASSERT_TRUE(bench.processor.queue().empty());
  TEST_ASSERT_TRUE(!bench.processor.state().homed());
  TEST_ASSERT_TRUE(!bench.processor.state().estop());  // a SENSOR_FAULT is not an ESTOP
  TEST_ASSERT_TRUE(bench.processor.state().drivers_enabled());
  host_fas::state() = host_fas::State();
  healthy_chip();
}

// ---- HOME (S5) ----------------------------------------------------------------------------------------------------

void test_home_z_raises_at_the_slow_homing_duty_and_is_done_at_the_top_switch() {
  boot_once();
  set_switches(false, true);  // the carriage is at the bottom (a second processor, so the move does not look like a LIMIT_Z)
  GlueBench bench;
  bench.processor.poll_z(2000);
  bench.processor.poll_z(2020);
  host_arduino::log().clear();
  TEST_ASSERT_EQUAL_STRING("ok\n", bench.send("HOME Z").c_str());
  TEST_ASSERT_TRUE(logged(w(kL298In1, HIGH)) && logged(w(kL298In2, LOW)));  // IN1 = raise
  TEST_ASSERT_TRUE(logged(ledc(chessbot::z_duty_to_ticks(chessbot::config::kZHomeDutyPercent, chessbot::config::kZMotorPwmResolutionBits))));
  TEST_ASSERT_TRUE(!logged(ledc(chessbot::z_duty_to_ticks(chessbot::config::kZDutyStartPercent, chessbot::config::kZMotorPwmResolutionBits))));
  set_switches(false, false);
  bench.processor.poll_z(2100);
  bench.processor.poll_z(2200);
  TEST_ASSERT_TRUE(Serial.tx == "ok\n");  // still raising: no done yet
  set_switches(true, false);  // the top switch
  Serial.tx.clear();
  bench.processor.poll_z(2300);
  bench.processor.poll_z(2320);
  TEST_ASSERT_EQUAL_STRING("done\n", Serial.tx.c_str());  // the homed flag of Z is set; the joints were not asked for
  TEST_ASSERT_TRUE(bench.processor.state().homed_z() && !bench.processor.state().homed_joints());
  rest_at_top(bench);
}

void test_a_full_home_sets_the_step_origin_from_the_sensor_angles_without_moving_a_joint() {
  boot_once();
  healthy_chip();
  Serial.type("RESET\nENABLE\n");
  loop();
  run_loop_for(50);
  host_arduino::log().clear();
  Serial.tx.clear();
  Serial.type("HOME\n");
  loop();
  TEST_ASSERT_EQUAL_STRING("ok\n", Serial.tx.c_str());  // Z is at TOP already: the joint part starts, no done yet
  Serial.tx.clear();
  run_loop_for(2000);
  TEST_ASSERT_EQUAL_STRING("done\n", Serial.tx.c_str());
  const chessbot::MotionConfig motion = chessbot::MotionConfig::from_project();
  TEST_ASSERT_TRUE(logged("fas0.setposition " + std::to_string(chessbot::angle_to_steps(motion, 180.0))));  // alpha: r = 0.5
  TEST_ASSERT_TRUE(logged("fas1.setposition " + std::to_string(chessbot::angle_to_steps(motion, 90.0))));   // beta: r = 0.25
  for (const std::string& event : host_arduino::log()) {  // no pulse, no pin: the origin is a counter, not a move
    TEST_ASSERT_TRUE(event.find("moveto") == std::string::npos && event.find("forcestop") == std::string::npos);
    TEST_ASSERT_TRUE(event.rfind("write " + std::to_string(kTb6600Ena1) + " ", 0) != 0);
    TEST_ASSERT_TRUE(event.rfind("write " + std::to_string(kTb6600Ena2) + " ", 0) != 0);
  }
  TEST_ASSERT_TRUE(g_processor.state().homed());
  Serial.tx.clear();
  Serial.type("POS\n");
  loop();
  TEST_ASSERT_TRUE(Serial.tx.find("A=180 B=90 SA=180 SB=90 NA=" + std::to_string(chessbot::angle_to_steps(motion, 180.0))) != std::string::npos);
  Serial.type("RESET\n");
  loop();
  host_fas::state() = host_fas::State();
  Serial.tx.clear();
}

void test_home_with_the_joints_is_error_4_without_usable_sensors_and_a_zstop_aborts_it_without_a_done() {
  boot_once();
  healthy_chip();
  Serial.type("RESET\nENABLE\n");
  loop();
  run_loop_for(50);
  Serial.tx.clear();
  Serial.type("HOME\nZSTOP\n");
  loop();
  TEST_ASSERT_EQUAL_STRING("ok\nok\n", Serial.tx.c_str());  // the ZSTOP ended the homing
  Serial.tx.clear();
  run_loop_for(2000);
  TEST_ASSERT_TRUE(Serial.tx.empty());  // no done, ever
  TEST_ASSERT_TRUE(!g_processor.state().homed());
  host_wire::chip().present = false;
  run_loop_for(chessbot::config::kSensorNoAnswerMs + 200);  // a SENSOR_FAULT
  Serial.tx.clear();
  Serial.type("HOME\nHOME AB\nHOME Z\n");
  loop();
  TEST_ASSERT_EQUAL_STRING("error:4\nerror:4\nok\ndone\n", Serial.tx.c_str());  // the angles are needed by the joint forms only
  healthy_chip();
  Serial.type("RESET\n");
  loop();
  Serial.tx.clear();
  host_fas::state() = host_fas::State();
}

void test_the_project_default_is_the_spec_behaviour_a_move_needs_homing() {
  TEST_ASSERT_TRUE(!chessbot::config::kBenchMoveWithoutHoming);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_the_first_calls_of_setup_are_the_pin_levels_and_serial_comes_after);
  RUN_TEST(test_tb6600_ena_pins_are_driven_high_and_z_motor_pins_low);
  RUN_TEST(test_each_pin_level_is_written_before_the_pin_becomes_an_output);
  RUN_TEST(test_serial_starts_at_the_configured_baud_with_the_configured_rx_buffer);
  RUN_TEST(test_the_joint_steppers_are_connected_right_after_the_pin_levels_and_never_get_an_ena_pin);
  RUN_TEST(test_nothing_is_sent_at_boot_and_only_the_known_pins_and_peripherals_are_touched);
  RUN_TEST(test_the_z_pwm_channel_and_the_limit_switch_interrupts_are_set_up_after_the_pin_levels_and_drive_nothing);
  RUN_TEST(test_the_servo_gets_no_pulse_at_boot_and_its_pin_is_not_attached_to_ledc);
  RUN_TEST(test_a_session_gets_the_exact_replies);
  RUN_TEST(test_the_ena_pins_follow_enable_and_disable_and_estop_never_touches_them);
  RUN_TEST(test_in_an_estop_disable_drives_the_ena_pins_low_and_enable_does_not_touch_them);
  RUN_TEST(test_an_overlong_line_gets_one_error_1_and_the_next_line_still_works);
  RUN_TEST(test_a_line_split_across_loop_calls_is_reassembled);
  RUN_TEST(test_the_loop_enforces_the_heartbeat_as_a_controlled_stop_that_leaves_the_ena_pins_alone);
  RUN_TEST(test_the_driver_gates_answer_through_main_and_write_no_pin);
  RUN_TEST(test_a_move_reaches_the_library_as_speed_acceleration_and_an_absolute_target_per_joint);
  RUN_TEST(test_wait_answers_done_through_the_real_hardware_once_the_joints_arrived);
  RUN_TEST(test_disable_estop_and_reset_stop_both_joints_and_never_touch_an_ena_pin_except_disable);
  RUN_TEST(test_a_move_the_library_refuses_is_an_estop_and_both_joints_are_stopped);
  RUN_TEST(test_the_main_loop_polls_the_motion_queue);
  RUN_TEST(test_zdown_sets_the_l298_levels_and_the_duty_and_the_bottom_switch_brakes_with_ena_fully_on);
  RUN_TEST(test_zup_drives_in1_high);
  RUN_TEST(test_estop_and_reset_brake_z_through_the_pins_and_disable_leaves_z_alone);
  RUN_TEST(test_the_limit_switch_interrupt_makes_in1_equal_in2_only_for_the_limit_the_motor_drives_to);
  RUN_TEST(test_the_loop_polls_z_and_sends_done_and_the_alarms);
  RUN_TEST(test_the_first_grip_sets_the_channel_up_loads_the_pulse_and_only_then_attaches_the_pin);
  RUN_TEST(test_a_later_grip_only_changes_the_duty_and_an_out_of_range_grip_touches_nothing);
  RUN_TEST(test_grip_needs_neither_drivers_nor_homing_and_is_refused_in_an_estop);
  RUN_TEST(test_the_i2c_bus_starts_after_the_pin_levels_with_the_configured_pins_clock_and_timeout_and_boot_sends_nothing_to_the_chip);
  RUN_TEST(test_the_scanner_does_at_most_one_register_access_per_loop_pass_and_pos_reports_the_averaged_angles);
  RUN_TEST(test_a_chip_that_stops_answering_is_one_sensor_fault_and_reset_brings_the_sensors_back);
  RUN_TEST(test_a_reading_out_of_range_or_a_low_vdd_is_a_sensor_fault);
  RUN_TEST(test_a_sensor_fault_decelerates_the_joints_never_forces_them_and_leaves_the_ena_pins_alone);
  RUN_TEST(test_home_z_raises_at_the_slow_homing_duty_and_is_done_at_the_top_switch);
  RUN_TEST(test_a_full_home_sets_the_step_origin_from_the_sensor_angles_without_moving_a_joint);
  RUN_TEST(test_home_with_the_joints_is_error_4_without_usable_sensors_and_a_zstop_aborts_it_without_a_done);
  RUN_TEST(test_the_project_default_is_the_spec_behaviour_a_move_needs_homing);
  return UNITY_END();
}

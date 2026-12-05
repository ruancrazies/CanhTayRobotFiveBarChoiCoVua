# Vibe Coding Spec: Five-Bar Chess Robot

English build spec for AI coding agents (Claude, Cursor, etc.) and the human operator. It covers a five-bar chess-playing robot arm with computer vision. All code, identifiers, comments, logs, docs and protocol text are in English. **Only user-facing GUI strings are Vietnamese** (see section 11).

## 1. How to use this spec

- Keep this file in the repo (docs/SPEC.md) or in the Claude Project knowledge. Section 2 is the condensed rule set to use as project instructions.
- Work phase by phase (section 12). Give the AI one phase plus the sections it needs, never the whole system at once.
- Every phase has a definition of done. Do not start the next phase until it is met.
- Touch real hardware only from phase 4. Before that, use the ESP32 simulator (phase 3).
- Any value marked [TO CONFIRM] (section 13) must live in config/settings.yaml (listed under its `assumed:` key until it is confirmed on the real hardware) and be asked about, never guessed.

## 2. Invariant rules for the AI

1. **Single source of truth for the game:** only GameState (wrapping python-chess) may change the position. Camera results are accepted only when they match a legal move, and never overwrite the position.
2. **core/ never imports gui/.** The GUI only listens to Event Bus events and sends requests back through the Event Bus. The FSM decides whether to accept a request.
3. **Separate game state (GameState) from operating phase (FSM).**
4. **Move Detector runs only in WAIT_HUMAN.** The robot arm must never be mistaken for a human hand.
5. **PC computes, ESP32 does real time and safety.** Never put safety logic only on the PC.
6. **Protocol is declared once:** config/protocol_commands.py (PC) and include/protocol.h (firmware), with a test that cross-checks both.
7. **One place for every changeable value: config/settings.yaml.** A value is changeable if changing it changes behaviour, timing, geometry, limits, wiring, thresholds, sizes or paths. All of them live in config/settings.yaml, read through one typed loader (desktop_app/utils/settings.py). Per-machine values (Stockfish path, serial port) may be overridden in the git-ignored config/local.yaml, and `STOCKFISH_PATH` comes first. The firmware headers include/pins.h and include/config.h and docs/CONFIG_REFERENCE.md are GENERATED from settings.yaml (`python -m tools.gen_all`), never edited by hand; a test fails when they are stale. Only these stay in code: protocol words (commands, error codes, alarm codes), FSM transition rules, Vietnamese UI strings, mathematical or physical constants, and the PlatformIO package pins in platformio.ini. A test scans the sources for tunable literals; its single documented exception table is `ALLOWED_LITERALS` in tests/test_no_hardcoded_constants.py.
8. **Every dangerous action has a timeout and a stop path:** Z has a timeout, Serial has a heartbeat, ESTOP is always available.
9. **Every module has tests** (pytest on the PC; pure-logic tests on firmware where possible). A feature is not done without tests.
10. **Code style:** type hints, leveled logging (no print), English identifiers and comments.
11. **Language policy:** all user-visible GUI text is Vietnamese and lives only in desktop_app/gui/strings_vi.py. Internal enums, state names, alarm codes, config keys, logs and protocol stay English. Never put Vietnamese in core/, hardware/, kinematics/ or vision/.

## 3. Repository layout

```
chess-robot/
├─ docs/SPEC.md
├─ docs/CONFIG_REFERENCE.md   # GENERATED from config/settings.yaml: every key, value, unit, assumed or not
├─ desktop_app/
│  ├─ main.py
│  ├─ session.py             # DemoSession: stub robot, camera and engine, so the GUI can be played without hardware (--demo)
│  ├─ hardware_owner.py      # HardwareOwner: the real engine, Move Planner, Robot Commander on the serial port, camera and detector behind the GUI (phase 8)
│  ├─ vision_station.py      # VisionStation: Camera Manager, observer (YOLO or OpenCV fallback), calibration and the Move Detector thread; used by hardware_owner.py
│  ├─ console_runner.py      # the same state work with stubs, on the console
│  ├─ core/                  # must not import gui/
│  │  ├─ event_bus.py
│  │  ├─ game_state.py
│  │  ├─ fsm.py
│  │  ├─ move_planner.py
│  │  ├─ engine.py           # Stockfish via UCI
│  │  └─ health.py
│  ├─ vision/                # pure logic: no Qt, no gui/core/hardware/kinematics; cv2 and ultralytics load lazily
│  │  ├─ observation.py      # ObservedGrid / SquareObservation: what every detector produces
│  │  ├─ camera_manager.py
│  │  ├─ calibration.py      # board homography (NumPy), square assignment, calibration.json, rectify
│  │  ├─ intrinsics.py       # checkerboard poses, cv2.calibrateCamera, intrinsics in calibration.json
│  │  ├─ undistort.py        # maps from the intrinsics, frame undistortion, board-vs-image mismatch rule
│  │  ├─ yolo_detector.py    # 14-class contract, detections -> ObservedGrid, Ultralytics backend
│  │  ├─ opencv_fallback.py
│  │  └─ move_detector.py
│  ├─ kinematics/
│  │  ├─ five_bar.py         # FK, IK, Jacobian, singularity margin
│  │  ├─ trajectory.py
│  │  ├─ dimension.py        # geometry, square centers, park/capture zones
│  │  ├─ correction_map.py
│  │  └─ board_mapping.py    # affine fit of four measured corner squares to all 64 offsets
│  ├─ hardware/
│  │  ├─ protocol.py
│  │  ├─ serial_link.py
│  │  ├─ robot_commander.py
│  │  └─ esp32_simulator.py  # simulator for testing without hardware
│  ├─ gui/                   # PySide6: tabs Play, Log, Calibration, Maintenance, Settings
│  │  └─ strings_vi.py       # ALL Vietnamese UI text lives here
│  └─ utils/theme.py
├─ config/                   # settings.yaml (ALL changeable values), local.yaml (git-ignored overlay), local.example.yaml, protocol_commands.py
├─ tools/                    # gen_firmware_config.py, gen_config_reference.py, gen_all.py, settings_doc.py
├─ data/                     # games/, models/yolo/, calibration/, correction_map.json
├─ tests/
└─ firmware/                 # PlatformIO, ESP32
   ├─ platformio.ini
   ├─ include/               # pins.h, config.h (both GENERATED from config/settings.yaml), protocol.h
   └─ src/                   # main.cpp, serial_cmd.cpp, motion.cpp, zaxis.cpp, gripper.cpp, sensors.cpp, safety.cpp
```

## 4. Hardware constants and settings (source of truth)

**config/settings.yaml is the single source of truth for every changeable value.** The tables below describe the values and why they are what they are; the file holds them. Structure of the file:

- Sections: `geometry`, `drive`, `pins`, `electrical` (`tb6600`, `limit_switches`, `ads1115`, `as5600`, `z_axis`, `servo`), `serial`, `timeouts`, `motion`, `firmware`, `commander`, `link`, `simulator`, `engine` (the five difficulty modes of section 9), `grasp`, `layout` (capture, reserve and park slots, reserve contents), `correction_map` (the file of section 6.5, its largest offset and its learn gain), `vision` (camera, calibration, YOLO, OpenCV fallback and the Move Detector thresholds of section 8), `gui` (window, font, board, camera view and panel sizes, refresh and notice timing, log length, jog steps), `paths`, `logging`.
- Units are part of the key name (`_ms`, `_us`, `_deg`, `_deg_s`, `_deg_s2`, `_mm`, `_hz`, `_bytes`, `_bits`, ...); every value has a comment directly above it saying what it is. Numbers without a unit (counts, GPIO numbers, ratios) are listed in `DIMENSIONLESS` of tools/settings_doc.py. `null` means "not decided yet": code that needs the value refuses to run, and the firmware constant is 0.
- The top-level `assumed:` list holds the dotted key path of every value that is not yet confirmed on the real hardware (the owner replaces them later; delete the key from the list when it is confirmed). **Every assumed key must exist in settings.yaml**, and a test enforces it. Placeholder checks (grasp angles, capture/reserve/park layout, reserve contents) are derived from this list.
- Reading: `desktop_app/utils/settings.py` loads and validates the file into frozen dataclasses. An unknown key, a missing key or a wrong type is rejected, with the dotted path in the message. Every PC module, the console runner, the Commander, the simulator and the tests read it through this loader; there is no second source.
- Overrides, in this order of precedence: the `STOCKFISH_PATH` environment variable (the Stockfish path only), then config/local.yaml (git-ignored; copy config/local.example.yaml), then settings.yaml. local.yaml uses the same keys but may override ONLY `engine.path` and `serial.port` (`LOCAL_OVERLAY_KEYS` in settings.py): any other key, a joint limit or a Z timing included, is a `ConfigError`, because the firmware headers are generated from the committed settings.yaml alone and an overlay would make the PC and the firmware disagree about a safety limit. It is validated like the main file and cannot change `assumed`.
- Generated files: `python -m tools.gen_all` writes firmware/include/pins.h, firmware/include/config.h (see section 10) and docs/CONFIG_REFERENCE.md from the committed settings.yaml only (never from local.yaml or the environment). **After editing settings.yaml run `python -m tools.gen_all` and commit the result**; tests/test_generated_files.py regenerates the files in memory and fails when a committed file differs. `python -m tools.gen_all --check` does the same from the command line.
- platformio.ini cannot read settings.yaml, so its `monitor_speed` repeats `serial.baud`; a test checks they are equal.

### 4.1 Geometry and motion

| Symbol | Meaning | Value |
| --- | --- | --- |
| l | Distance between the two motor axes | 100 mm |
| m | Driving link length | 200 mm |
| n | Driven link length | 250 mm |
| k | Motor axes to near edge of board (border included) | 150 mm |
| s | Square size | 31 mm |
| border | Board border | 26 mm |
| h | Z travel | 70 mm |
| f | TB6600 microstepping | 16 (SW1 OFF, SW2 OFF, SW3 ON) |
| i | Gear ratio, motor to driving link | 1 (direct drive, confirmed) |
| pulses/rev | 200 × f × i | 3200 when i = 1 |
| θ | Joint angle resolution | 0.1125° when i = 1 |

**Coordinate frame:** origin O at the midpoint of the two motor axes, +Y toward the board. Motor #1 sits at (−l/2, 0) and turns by angle α; motor #2 sits at (+l/2, 0) and turns by angle β. The 300 mm square board is centered on the Y axis, board center at (0, 300). Rank 1 is nearest the robot, file A is on the left (x < 0). Square center: `x = −108.5 + 31·file` (A = 0), `y = 191.5 + 31·(rank − 1)`.

### 4.2 ESP32 pin map

| Pin | Connected to | Note |
| --- | --- | --- |
| D13 | TB6600 #1 ENA- | joint 1 (α) |
| D14 | TB6600 #1 DIR- | |
| D27 | TB6600 #1 PUL- | |
| D26 | TB6600 #2 ENA- | joint 2 (β) |
| D25 | TB6600 #2 DIR- | |
| D33 | TB6600 #2 PUL- | |
| D4 | L298 ENA | Z motor PWM, about 10 kHz |
| D18 | L298 IN1 | raise direction |
| D19 | L298 IN2 | lower direction |
| D21 / D22 | AS5600 #1 (α) SDA / SCL | bus Wire, address 0x36 |
| RX2 (D16) / TX2 (D17) | AS5600 #2 (β) SDA / SCL | bus Wire1, address 0x36 |
| D32 | SG90 PWM | 50 Hz, separate LEDC channel/timer |
| D35 | Limit switch #1 (TOP) | input only, external 10 kΩ pull-down |
| D34 | Limit switch #2 (BOTTOM) | input only, external 10 kΩ pull-down |

### 4.3 Electrical conventions

- **TB6600:** common-anode wiring. The three (+) inputs go to 3V3 and the three (−) inputs go to GPIOs; a LOW GPIO makes the opto conduct. **Active ENA means driver OFF:** GPIO HIGH or floating = driver enabled; GPIO LOW = driver disabled. Therefore the firmware drives the ENA pins itself (HIGH to enable, LOW to disable) and calls `setAutoEnable(false)` on both steppers; it does **not** call FastAccelStepper's `setEnablePin()`, which (0.33.14) drives the pin to the disabled level at the moment it is called and would release both joints at boot. Configure these pins at the very start of setup().
- **Limit switches (NC):** COM to 3V3, NC to the signal pin, 10 kΩ pull-down. Normally HIGH; actuated or wire broken = LOW (fail-safe). Debounce 5–10 ms in firmware.
- **AS5600 on this machine (2026-12-02):** the ADS1115 was removed; `firmware/src/main.cpp` reads each AS5600 over its own I2C bus and sends the angle in degrees in `STAT` (-1 = no answer, -2 = no magnet). The analog design below describes the older firmware.
- **AS5600 (analog, full range 0–100% of Vdd, default OUTS = 00, not programmed):** ADS1115 (I2C D21 SDA, D22 SCL, address 0x48 with ADDR tied to GND) A0 = AS5600 #2 (β), A1 = AS5600 #1 (α), A2 = Vdd, PGA ±4.096 V. Compute `r = V_OUT / V_A2` and sensor angle `θ = k·r·360° + b`. If `r < 0.02` or `r > 0.98`, raise `!alarm:SENSOR_FAULT`. System error is about ±1°, so use it only for lost-step detection and homing. Stage 4b-3 (S4) decides the rest:
  * **k and b are settings, per sensor** (`electrical.as5600.joint1_alpha_k`, `joint1_alpha_b_deg`, `joint2_beta_k`, `joint2_beta_b_deg`; they are `assumed:` until measured, the neutral values are k = 1, b = 0). The firmware does not read a file and the protocol has no command for them: to calibrate, edit the four values in `config/settings.yaml`, run `python -m tools.gen_all` and flash again. k may be negative (it flips the direction) and is never 0. The old `data/calibration/encoder_calibration.json` is not used by the firmware.
  * **Driver.** A small register-level ADS1115 driver on `Wire` (no extra library): single-shot, single-ended conversions of A1, A0 and A2 in turn at `electrical.ads1115.data_rate_sps` (the 4.096 V PGA code is `pga_full_scale_v`), one scan being the three of them. The result is `volts = raw × 4.096 / 32768`. `average_samples` complete scans are averaged (the mean of `r`, per sensor) into one reading, which is published every `average_samples` scans. The conversion arithmetic, the averaging and the fault rules are hardware independent and unit tested on the host.
  * **Never blocking.** The scanner is a state machine polled once per loop pass: at most one register access per pass, and the wait for a conversion is a time comparison, not a delay. The I2C clock is `i2c_clock_hz` and one transaction blocks for at most `i2c_timeout_ms` (the `Wire` timeout), so a hung bus cannot freeze the loop for more than that.
  * **SENSOR_FAULT** is raised once (latched until RESET) when: `r` of either sensor is below `r_fault_low` or above `r_fault_high`; the Vdd reading (A2) is below `vdd_min_v` (then `r` means nothing); or the ADS1115 has not completed a conversion for `no_answer_fault_ms` (the chip does not answer, a wire is cut, the bus hangs). It is a **controlled stop, not an ESTOP**: both joints decelerate, Z is stopped and braked, the motion queue is cleared (a pending WAIT never sends its `done`), the drivers stay enabled, the ESTOP flag is not set, the homed flag is cleared (homing is mandatory), and `!alarm:SENSOR_FAULT` is sent once. RESET clears the fault and starts the scanner again.
  * **POS** reports the angles the sensors measure in `SA` (α) and `SB` (β), the published average; both are 0 when there is no reading (before the first reading, after a SENSOR_FAULT until RESET, and when the sensors are disabled).
  * **STEP_LOSS stays with the PC**: it compares `SA`/`SB` with the commanded angles (`system_error_deg`); the firmware only measures.
  * **BENCH ONLY:** `electrical.ads1115.enabled: false` never reads the chip (no SENSOR_FAULT, `SA` and `SB` stay 0, and a HOME that moves the joints is `error:4` because it needs the angles). `true` is the SPEC behaviour.
- **Z axis:** DC motor through L298, IN1 = raise, IN2 = lower. Only two positions: TOP (limit #1, homing reference) and BOTTOM (limit #2). A limit switch stops the motor inside the interrupt. Timeout per move is about 1.5 × the full-travel time.
- **SG90 servo:** pulse 500–2500 µs for 0–180°, separate 5 V supply, common GND with the ESP32.

## 5. Serial protocol

Line-based text, G-code style, each command ends with a newline. Format: `NAME KEY=value ...`, for example `MOVE A=135.4 B=44.6 F=60`. Angles in degrees, lengths in mm, decimal point is a dot. Baud rate: `serial.baud` of config/settings.yaml (assumed, [TO CONFIRM]; suggested 115200).

### 5.1 Commands

| Command | Function | Response |
| --- | --- | --- |
| HOME [Z] [AB] | Homing. No argument: Z first (raise until limit #1), then the two joints using AS5600. When it moves the joints (no argument, or `AB`) it needs the drivers enabled; `HOME Z` does not. HOME never enables the drivers: the PC sends ENABLE first. The joint part sets the step origin from the measured angles and moves nothing (section 10.2, Homing); it needs usable sensors (section 4.3). A new HOME replaces a running one; a MOVE is `error:4` while any HOME runs | ok, then done; error:6 if it moves the joints while the drivers are disabled; error:4 for `AB` without Z at TOP or when the sensors are unusable (disabled, faulty or without a reading); error:2 when Z has to move and `electrical.z_axis.full_travel_ms` is still unmeasured (`null`: the timeout cannot be computed) |
| MOVE A=<α> B=<β> F=<speed> | Move both joints to target angles at F (deg/s, the speed of the faster joint; both joints finish together) with the acceleration of the last ACCEL. No Z parameter | ok when queued; error:2 if α or β is outside `motion.joint_limits` or F is above `motion.max_speed_deg_s`; error:6 if the drivers are disabled; error:4 if not homed, Z not at TOP or Z still moving; error:3 if the queue is full |
| JOG A=<step α> B=<step β> F=<speed> | The manual tool, **independent of homing and of the sensors**: turn the joints by A and B degrees (relative, either sign; 0 = that joint stays) from where they stand, at F, with the acceleration of the last ACCEL. It becomes the MOVE to (where the joints stand) + (A, B) and runs through the queue, so WAIT gives its done and DISABLE, ESTOP, RESET and the heartbeat stop it. Needs no homing and no sensor reading; before homing the soft limits are NOT checked (the step count is counted from power-up and says nothing about the real angle), so each step is capped by `motion.jog_max_step_deg` and the operator watches the arm. Once homed, the target must also be inside `motion.joint_limits` | ok when queued; error:2 if the size of A or B is above `motion.jog_max_step_deg` (or it is null), F is above `motion.max_speed_deg_s`, or (homed only) the target is outside `motion.joint_limits`; error:6 if the drivers are disabled; error:4 if Z is not at TOP or still moving, a HOME is running, or the joints are not idle (a MOVE queued or running, or a joint still turning) |
| ZUP | Raise Z until limit #1 triggers. Z already at TOP: nothing moves and `done` follows `ok` at once. A ZDOWN that is running is **reversed** (see "Z reversal" below): Z is braked, the motor is driven upward only after `electrical.z_axis.reverse_settle_ms`, and the replaced move never sends its done. A ZUP that is already running is not restarted: `ok`, no new ramp, no new timeout, one `done`. Needs no joint driver. Refused with `error:2` while `electrical.z_axis.full_travel_ms` is null | ok, then done; `!alarm:Z_TIMEOUT` instead of done when the switch is not reached in time |
| ZDOWN | Lower Z until limit #2 triggers (same rules as ZUP, with the directions swapped). Refused with `error:4` while a MOVE is queued or running or a joint is still turning (the Z-joint interlock, see section 5.2, check 5) | ok, then done; `!alarm:Z_TIMEOUT` instead of done when the switch is not reached in time; error:4 while the joints are busy |
| ZSTOP | Stop and brake Z immediately (electric brake: L298 ENA fully on, IN1 equal IN2); the done of a ZUP / ZDOWN that was running is cancelled | ok |
| ACCEL S=<deg/s²> | Acceleration for following MOVEs (before any ACCEL it is `motion.max_accel_deg_s2`) | ok; error:2 if above `motion.max_accel_deg_s2` |
| GRIP S=<0–180> | Gripper servo angle: pulse `electrical.servo.pulse_at_0_deg_us` at 0° to `pulse_at_180_deg_us` at 180°, linear. The servo gives no feedback, so `ok` comes at once and the PC waits `commander.grip_settle_ms`. Needs neither the drivers nor homing nor a Z position (the PC sequences GRIP with Z down). The servo gets no pulse at all before the first GRIP | ok; error:2 if S is outside `electrical.servo.angle_min_deg` … `angle_max_deg` (default 0 to 180); error:5 in an ESTOP |
| ENABLE / DISABLE | Enable / disable both TB6600 drivers. DISABLE also clears the homed flag: homing is mandatory afterwards, and ENABLE does not restore it. DISABLE also stops the joint pulses and clears the whole motion queue (see "DISABLE rules" below) | ok |
| WAIT | Wait for the motion queue to drain | ok, then done; the done is cancelled if the queue is cleared first (see "Cancelled done" below) |
| POS | Commanded angles (A, B: the target of the last MOVE started, or the angle the steps issued so far correspond to when the joint has not arrived), AS5600 angles (SA, SB: the measured angles of section 4.3, 0 when there is no reading), steps issued (NA, NB: counted from power-up, step 0 = angle 0 until HOME exists), Z state (TOP / BOTTOM / MID, from the debounced limit switches: MID at power-up until a switch has been seen actuated for the whole debounce window, and MID while Z travels or when both switches read actuated) | one line, then ok |
| INFO | Firmware and protocol version | one line, then ok |
| PING | Heartbeat from the PC | ok |
| ESTOP | Stop joint pulses (drivers stay enabled), stop and brake Z, set ESTOP flag. Accepted again while already in ESTOP: harmless, and it answers the alarm again | !alarm:ESTOP |
| RESET | Clear ESTOP and alarms; homing is mandatory afterwards | ok |

**While the ESTOP flag is set** only POS, INFO, PING, ZSTOP, ESTOP, RESET and DISABLE are accepted. Every other command, including ENABLE, is answered `error:5`; ENABLE works again after RESET. The ESTOP check comes after parsing, so an unknown command is still `error:1` and a bad parameter still `error:2`. A repeated ESTOP while already in ESTOP is accepted and harmless: the answer is `!alarm:ESTOP` again and nothing else changes. DISABLE is accepted in ESTOP and clears the homed flag there too. RESET clears ESTOP but leaves the drivers as ENABLE or DISABLE last set them.

**Z reversal.** This is the one rule for ZUP, ZDOWN and the Z part of HOME. A ZUP, a ZDOWN or the Z part of a HOME that arrives while Z is moving the other way (or is waiting to start the other way) answers `ok`, brakes Z at once (L298 ENA fully on, IN1 equal IN2) and drives the motor in the new direction only after `electrical.z_axis.reverse_settle_ms` (assumed, 100 ms) has passed since the brake; `0` reverses at once. The ramp and the timeout of the new move start with the motor, not with the command. The replaced move never sends its done and the new move sends exactly one. A command during the wait in the direction the motor will take does not extend the wait; one against it only changes the target. If Z is already at the new target when the command arrives, nothing is driven and `done` follows `ok` at once. ZSTOP, ESTOP, RESET and a heartbeat timeout cancel a reversal that is waiting: the motor is never driven. A command in the direction Z already moves is not a reversal: the motor is not touched and no ramp or timeout is restarted; the move is, however, the latest command's from then on (a ZUP, ZDOWN or HOME that takes it over owns the one `done`, and the duty and the timeout are those of its kind). A Z that was stopped (braked, not moving) is not a running move: a command after a ZSTOP starts at once. The firmware core, the Python simulator and the wire-compat scripts follow this rule and are held to it by tests.

**DISABLE rules.** DISABLE is accepted at any time (also in an ESTOP) and always answers `ok`. In this order it: stops the joint pulses, clears the whole motion queue (MOVEs that are queued or running are discarded, not drained, and the joints stay where they stopped), drives both ENA pins to the disabled level, and clears the homed flag. A HOME that still has the joints to do (no argument, or `AB`) is aborted as a ZSTOP aborts a homing: the joint part never runs, the homed flag is not set and **no done is sent**. A `HOME Z` carries on, because Z needs no joint driver, and sends its done; a running ZUP or ZDOWN also carries on and sends its done. DISABLE never moves Z by itself.

**Cancelled done.** A `done` is sent only when the motion it waits for really finished. When the motion queue is cleared without finishing, every WAIT that is pending is cancelled: its `ok` was already sent and **its done is never sent**. The queue is cleared by DISABLE, ESTOP, RESET, a heartbeat timeout (HB_TIMEOUT) and the start of a new HOME, and the rule is the same for all five. A WAIT sent after the clear finds an empty queue and gets its done at once. Consequence for the PC: after it sends DISABLE it must stop waiting for the done of any WAIT or joint HOME it had pending (section 5.3); a DISABLE sent by another client leaves such a wait to hit its own timeout.

### 5.2 Responses

- `ok`: valid command accepted and queued.
- `done`: motion queue finished (after HOME or WAIT).
- `error:<code>`: 1 unrecognized; 2 missing or out-of-range parameter; 3 queue full; 4 not homed; 5 in ESTOP (the command is not one of those accepted in ESTOP, section 5.1); 6 drivers disabled (MOVE, JOG, or HOME when it moves the joints, while the drivers are disabled).
- `!alarm:<code>` sent asynchronously: `ESTOP`, `LIMIT_Z` (both Z switches active, or Z at TOP with the top switch released without a command), `Z_TIMEOUT`, `SENSOR_FAULT`; plus `STEP_LOSS` (raised by the PC, section 4.3) and `HB_TIMEOUT` (the heartbeat watchdog of section 10.2 expired).
- `!alarm:ESTOP` is also the answer to an ESTOP command received while already in ESTOP.
- **Order of checks.** One fixed order for every received line; the first check that fails decides the reply and nothing after it runs. The firmware core, the PC simulator and the wire-compat model all follow it (declared as `CHECK_ORDER` in `config/protocol_commands.py` and `CB_CHECK_ORDER` in `firmware/include/protocol.h`):
  1. unrecognized command name: `error:1`;
  2. missing, malformed or out-of-range parameter: `error:2`. Out of range means outside the joint soft limits (`motion.joint_limits`) for MOVE, above `motion.max_speed_deg_s` for F, above `motion.max_accel_deg_s2` for ACCEL S, outside `electrical.servo.angle_min_deg` … `angle_max_deg` for GRIP S, and for JOG a step above `motion.jog_max_step_deg`, F above `motion.max_speed_deg_s` or (homed only) a target outside the joint soft limits. This check also runs in an ESTOP, before check 3, and a ceiling that is `null` in settings.yaml refuses every MOVE (and every JOG);
  3. the ESTOP flag is set and the command is not accepted in an ESTOP: `error:5`;
  4. the command needs the joint drivers and they are disabled: `error:6`. This applies to MOVE, to JOG and to HOME with no argument or with `AB`; `HOME Z` and every other command skip this check;
  5. the command needs a homed arm: `error:4`. This applies to MOVE (not homed, Z not at TOP **or a Z move still running or waiting out a reversal** (the debounced TOP stays true for a moment after Z has started down), or a HOME is running: the bench setting does not skip the last three), and to ZDOWN **while a MOVE is queued or running or a joint is still turning** (the ramp of a controlled stop included). Together these are the **Z-joint interlock**: the arm never moves with Z away from TOP and Z never goes down while the arm moves; the firmware enforces it itself and, as a last line, answers `!alarm:ESTOP` and starts nothing when a queued MOVE is about to start with Z away from TOP; a HOME that moves the joints is also `error:4` when it is `AB` without Z at TOP, or when the sensors are unusable (`electrical.ads1115.enabled: false`, a latched SENSOR_FAULT, or no reading published yet); JOG needs no homing and no sensor, but is `error:4` when Z is not at TOP or still moving, a HOME is running, or the joints are not idle;
  6. the motion queue has no room: `error:3` (MOVE only; the command is not queued).

### 5.3 Rules for the PC side

- Send MOVE commands one at a time. ok means queued and returns immediately, so a window of unacknowledged commands cannot bound the ESP32 queue. On error:3 retry the same MOVE after a short delay and give up after a timeout. Pipelining may return in phase 4 once the real queue depth is known.
- Send PING periodically. If the ESP32 misses heartbeats beyond the threshold it stops safely (section 10).
- **Check the joint limits before the first command of a chain.** The firmware answers a MOVE outside `motion.joint_limits` with `error:2`, and by then the arm has carried out every command before it. So the Move Planner refuses a chain with any point outside the limits (no chain exists), and the Robot Commander checks every point of every leg of the chain, the first point of a leg included, before it sends anything, WAIT and POS too. A chain refused this way is a `JointLimitError`: nothing was sent, no alarm is raised and the homing stays. With the limits null in settings.yaml nothing is checked, as in the firmware.
- **Stay in step.** Replies carry no tag and are matched by order, so a lost or damaged reply would shift every later `ok` / `error` onto the wrong command. The PC therefore treats as out of sync: a reply with no command in flight, a data line (POS, INFO) that does not belong to the oldest command or an `ok` for POS / INFO without its data line, `error:1` (the PC only sends declared commands), a line it cannot use while commands are in flight, and a command unanswered for `link.reply_timeout_ms`. Out of sync, the PC forgets what was in flight, stops the arm with an ESTOP, raises an alarm (homing is mandatory) and re-aligns the link with an `INFO` probe (its data line cannot be mistaken for an `ok`; every stale reply before it is discarded) before it sends anything else.
- After any alarm (ESTOP, LIMIT_Z, Z_TIMEOUT, SENSOR_FAULT, STEP_LOSS, HB_TIMEOUT), homing is mandatory.
- **Manual control is independent of homing and of the sensors.** The Manual and Maintenance tabs' joint steps use JOG while the arm is not homed (a capped relative step with Z at TOP, no soft limit) and a checked MOVE once it is homed. A SENSOR_FAULT that arrives while the arm is not homed and no HOME is in flight is published and remembered (HOME sends RESET first), but it does not end the running operation, because the firmware stopped nothing (section 10.2, Sensors).
- After DISABLE, homing is mandatory too, because DISABLE clears the homed flag in the firmware (section 5.1).
- **HOME is believed only after a check.** After HOME's `done` the PC sends `POS` and counts the arm as homed only when it says `Z=TOP` (a `done` may be a stale one, and Z may have moved since); otherwise it sends an ESTOP, is not homed and raises `HomingFailedError`.
- HOME never enables the drivers. Before a HOME that moves the joints the PC sends ENABLE (after RESET when an alarm is latched); without it HOME is `error:6`.
- The PC treats its own DISABLE as the end of every pending wait for a done (WAIT, HOME, and the wait of a ZUP or ZDOWN that was running): the operation that was waiting stops with a defined error, never hangs, and the PC starts no new operation until Z has finished the move that DISABLE did not cancel (section 5.1, "DISABLE rules").

## 6. Kinematics and trajectory

### 6.1 Formulas

```
Elbows:  A = (−l/2 + m·cos α,  m·sin α)
         B = (+l/2 + m·cos β,  m·sin β)

FK:      AB = |B − A|; require 0 < AB < 2n, otherwise raise an error
         w  = sqrt(n² − AB²/4)
         P  = (A + B)/2 + w·( (yA − yB)/AB ,  (xB − xA)/AB )

IK:      PD = hypot(x + l/2, y);   PC = hypot(x − l/2, y)
         require m − n ≤ PC, PD ≤ m + n, otherwise out of reach
         α = atan2(y, x + l/2) + acos((m² − n² + PD²) / (2·m·PD))
         β = atan2(y, x − l/2) − acos((m² − n² + PC²) / (2·m·PC))
         (elbows-out configuration only; never use elbows-in)

Steps:   N = 200·f·i·(angle − angle0) / 360
```

### 6.2 Conditions and test vectors

- **Singularity margin:** `μ = min(∠APB, 180° − ∠APB, φA, 180° − φA, φB, 180° − φB)`, where φ is the angle between the driving and driven link of the same branch. Require `μ ≥ 15°` at every pick point and every trajectory point.
- **Round trip:** FK(IK(P)) = P within 1e-6 mm for all 64 square centers.
- **Test vectors** (tolerance ±0.1°):

| Square | x, y (mm) | α | β |
| --- | --- | --- | --- |
| A1 | −108.5; 191.5 | 184.3° | 62.9° |
| H1 | 108.5; 191.5 | 117.1° | −4.3° |
| A8 | −108.5; 408.5 | 124.6° | 96.5° |
| H8 | 108.5; 408.5 | 83.5° | 55.4° |

- Over the 64 squares: α spans 83.5° to 184.3°; β spans −4.3° to 96.5°; the smallest μ is about 26° (squares A8, H8); the Jacobian condition number runs from 1.033 to 2.793 (tests allow ±0.005). Tests must confirm these numbers.

### 6.3 Trajectory

- The gripper path is a straight line from source to target, split into segments no longer than Δs (configurable, default 2 mm). Solve IK at each point and send `MOVE`; both joints finish together.
- **First version:** send plain MOVE commands at a fixed speed F, then measure straightness and vibration on the hardware. Only if needed upgrade to a trapezoidal velocity profile over the whole path (firmware uses FastAccelStepper low-level addQueueEntry), or send time-uniform joint points.
- Every trajectory point is checked for workspace and singularity, and its joint angles for the joint soft limits (`motion.joint_limits`; the limits are inclusive). On any violation, report an error **before sending any command**. A straight line in the plane is a curve in joint space, so the check covers every point, not only the end points of a leg: a leg can leave the limits between two points that are inside.

### 6.4 Pick-and-place sequence

`MOVE` above the source square (Z at TOP) → `ZDOWN` → `GRIP` close using the piece's grasp angle (`grasp` in config/settings.yaml) → `ZUP` → `MOVE` above the target square → `ZDOWN` → `GRIP` open → `ZUP`.

- **Capture:** remove the captured piece to the capture zone (off the board) first, then move the capturing piece.
- **En passant:** the captured pawn is on a different square than the target; remove it to the capture zone, then move.
- **Castling:** move the king first, then the rook.
- **Promotion:** move the pawn off the board, take the new piece from the reserve zone and place it on the promotion square.
- The capture zone (15 slots), reserve zone (4 slots) and park position (1 point) are read from `layout` in config/settings.yaml by dimension.py (`Zones.from_settings`) as lists of slots. Each slot must be off the board (the border counts as board), inside the workspace and have μ ≥ 15° (`motion.singularity_margin_deg`). The slots live in the `layout` section of settings.yaml and are listed under `assumed` until measured on the real board. Current values: capture slots at x in {−190, −225, −260} and y in {160, 195, 230, 265, 300}; reserve slots at x in {190, 225} and y in {200, 235}; park at (0, 120), which must be outside the camera view. [TO CONFIRM: slot pitch against the piece base diameter, park position against the camera view]

### 6.5 CorrectionMap

The geometry gives the centre of every square; the real board and the real arm never agree with it exactly. The CorrectionMap (`kinematics/correction_map.py`, file `data/correction_map.json`) holds the offset (dx, dy) in millimetres, in the robot frame, that the operator measured for each square after the mechanical calibration (phase 5).

- **Applied by the Move Planner:** the offset of a square is added to its centre before the target of every pick and place on that square, so the straight-line trajectory, the workspace check, the singularity check and the joint-limit check all see the corrected point. An empty map changes nothing (every offset is (0, 0)), and a change applies to the next chain without rebuilding the planner. Capture, reserve and park slots are not squares and are not corrected.
- **Bounded:** every offset is at most `correction_map.max_offset_mm` on either axis (below half a square, so a correction can never move a target onto the neighbouring square; the loader checks it). A larger value is refused, never clipped. The value is listed under `assumed` until measured.
- **The file:** `{"version": 1, "offsets": {"e4": [dx, dy], ...}}`, `correction_map.file` of settings.yaml relative to the repository root, rewritten atomically. A missing file is an empty map (no measurements yet). A file that is not valid JSON, has another version, names a square that does not exist or holds an offset over the bound is an error (`ConfigError` when the hardware owner builds its planner): it is never replaced by an empty map behind the operator's back.
- **Reset:** the Maintenance tab's reset empties the map and saves the empty file; a failed save is reported in the `MaintenanceDone` detail.
- **Learning rule:** `learn(square, error)` takes back `correction_map.learn_gain` of a measured landing error (landed minus aimed): new offset = old − gain × error; a result over the bound is refused and the old offset stays.
- **Entered by the operator:** the Maintenance tab takes the gripper over the geometric centre of one square plus a draft offset (`HoverRequest`, answered with `MaintenanceDone` action `hover`); the operator nudges X and Y by `gui.maintenance.offset_steps_mm` until the gripper stands over the true centre, then saves (`SetOffsetsRequest`, one square, all or nothing). The draft offset is the measured position minus the geometric centre, which is exactly what the map stores. The Calibration tab does the same for the four corner squares and fits the others (`kinematics/board_mapping.py`, affine least squares, residual per corner and RMS shown); the proposal for all 64 squares replaces the map only after the operator confirms, and a fit that needs an offset over the bound is refused, not clipped. Every change is saved to the file and published as `CorrectionMapChanged`; a failed save reverts the map. The probe also has a measure button (`MeasureOffsetRequest(square)`, answered with `OffsetMeasured` or a refused `MaintenanceDone` action `measure_offset`): it reads where the arm stands now (forward kinematics of the commanded angles, refused unless homed and both joints agree with their AS5600 within `start_tolerance_deg`) and fills the draft with that point minus the GEOMETRIC centre of the square, so an operator who put the gripper over the true centre by the joint jog can record it without typing. Nothing moves and nothing is saved; a result over `correction_map.max_offset_mm` is shown but not used.
- **Not learned automatically (open):** the table of section 7.2 says VERIFY updates the CorrectionMap, but the vision side only reports which piece type is on each square, not where inside the square it sits, so `learn` has no data source and nothing calls it.

## 7. GameState and FSM

### 7.1 GameState

Wraps `chess.Board`; the only place allowed to change the position.

- `commit_move(move, source)`: validates, updates, records history, emits `game_updated`. `source` is `human` or `engine`.
- `take_back(plies)`: demo only (`--demo`, the Take back button): undoes the last moves while the human is to move, saves and emits `game_updated` with no move. Never used on the real robot, where the pieces on the board would no longer match; a test checks that only the demo session calls it.
- `preview_move(move)`: returns a copy of the board after a trial move without changing the real position; used to compute the expected position for VERIFY.
- `pending_move`: the engine move, saved together with `current.fen` to data/games/pending.json from ENGINE_THINK until VERIFY succeeds; only then `commit_move(source=engine)`. If the app starts and finds a pending_move, it enters SETUP_CHECK, compares the camera with the position before and after that move, then redoes or cancels it.
- **Used slots (`zones.json`, next to the game files).** The capture slots filled and the reserve slots emptied are physical state, not something to guess from the move history after a crash (a move committed on restart has no chain in memory; the history may be lost; an emptied capture zone would be counted full again). So `{capture_used, reserve_used, fen, in_flight}` is rewritten atomically after every commit and, **before the first command of a chain is sent**, with `in_flight` = the slots that chain is going to fill. After a restart: a file behind the game by committed engine moves is caught up from the history; a chain still `in_flight` whose move the camera shows as made is committed with ITS slots (or, with no intent stored, the chain is planned again from the position before the move); a half-made chain (camera: neither position) stays unresolved until the operator has put every piece back (`fixed`, slots included) or emptied the capture zone. A missing file is rebuilt from the history with a warning; an unreadable one is refused, never guessed; a new game resets it.
- Provides FEN to Stockfish and `legal_moves` to the Move Detector.
- Saves `current.fen` and PGN after every commit so a game can be reloaded after an abrupt shutdown.
- Detects game end (checkmate, draw, no legal moves) and moves the FSM to GAME_OVER.

### 7.2 State table

| State | Work | Transitions |
| --- | --- | --- |
| IDLE | Program off (YOLO off): camera preview only, ESP32 still connected, heartbeat still sent, drivers still enabled | INIT when YOLO is switched on |
| INIT | Connect ESP32, camera, engine; load YOLO model; load config and calibration; check pending.json | CALIBRATE |
| CALIBRATE, then HOMING | CALIBRATE: check camera calibration. HOMING: home Z, then both joints. Mandatory at every startup, because the firmware rejects MOVE (error:4) until homed | CALIBRATE → HOMING → SETUP_CHECK |
| SETUP_CHECK | Camera confirms the required position; user picks side and mode, presses Start | WAIT_HUMAN, ENGINE_THINK, or PLAN (redo pending_move) |
| WAIT_HUMAN | Enable Move Detector; wait for a stable legal move (or manual confirm) | COMMIT_HUMAN |
| COMMIT_HUMAN | `commit_move(human)`; check game end | ENGINE_THINK or GAME_OVER |
| ENGINE_THINK | Ask Stockfish, store `pending_move` (not committed) | PLAN, or ERROR_RECOVER if the engine fails or times out |
| PLAN | Move Planner builds the command chain (capture, castling, promotion...) | ROBOT_EXEC, or ERROR_RECOVER if a point is invalid or no capture or reserve slot is free |
| ROBOT_EXEC | Send commands, wait for ok and done; Move Detector locked | VERIFY or ERROR_RECOVER |
| VERIFY | Robot to park position, capture image, YOLO compares piece types per square with the expected position; match → `commit_move(engine)` (updating the CorrectionMap here is open, section 6.5) | WAIT_HUMAN, GAME_OVER or ERROR_RECOVER |
| PAUSED | Keep GameState, Move Detector locked, robot at park position | The step that would have followed |
| ERROR_RECOVER | Entered from any running state on ESTOP, HB_TIMEOUT, SENSOR_FAULT, camera loss or a planning failure. Report error, highlight suspect squares, wait for Resync. After any alarm (ESTOP, LIMIT_Z, Z_TIMEOUT, SENSOR_FAULT, STEP_LOSS, HB_TIMEOUT), homing is mandatory; keep pending_move | WAIT_HUMAN, PLAN, ENGINE_THINK, HOMING or GAME_OVER |
| GAME_OVER | Show result, save PGN | INIT or SETUP_CHECK |

The arm moves only in HOMING, ROBOT_EXEC and VERIFY (return to the park position); ENGINE_THINK and PLAN only compute. Move detection is locked in every state except WAIT_HUMAN.

Rules clarified in phase 2:

- PAUSED resumes at the step that would have followed, not literally the previous state.
- CALIBRATE and HOMING are two separate states.
- A promoted pawn goes to the next free capture slot.
- A draw by threefold repetition or the 50-move rule ends the game only once it has actually occurred.
- The engine answer timeout is 5 s and the default mode is amateur.
- The Robot Commander refuses to send a pick-and-place chain through a real serial port while any grasp profile, reserve slot or the capture/reserve/park layout is still a placeholder, unless the operator explicitly enables a no-load bench mode, which logs a loud warning and never runs a full pick-and-place chain.
- ERROR_RECOVER exits only through Resync, and the exit is chosen from GameState alone: homing required → HOMING; game over → GAME_OVER; a pending move exists → PLAN; it is the engine's turn with no pending move (for example after an engine failure) → ENGINE_THINK; it is the human's turn → WAIT_HUMAN; otherwise → HOMING.
- An alarm that arrives while already in ERROR_RECOVER is accepted, keeps the state and only makes homing mandatory.
- Camera loss before a game is running (INIT, CALIBRATE, SETUP_CHECK) resyncs through HOMING without re-running INIT.
- A normal startup goes INIT → CALIBRATE → HOMING → SETUP_CHECK.
- The capture, reserve and park layout also carries an is_placeholder flag until it is confirmed on the real board.

### 7.3 Pause and YOLO on/off rules

- **Pause:** in WAIT_HUMAN it takes effect immediately; in ENGINE_THINK or PLAN wait for a proposed move, then stop before the robot moves; in ROBOT_EXEC finish the pick-and-place and VERIFY before entering PAUSED, so no piece is left hanging. The only immediate stop is the Emergency Stop button.
- **YOLO off (any phase):** finish the running robot chain, park the arm, raise Z, save FEN/PGN, then enter IDLE. If in the middle of ROBOT_EXEC, keep pending_move.
- **YOLO on:** enter INIT; if an unfinished game exists, ask whether to continue or start a new one. If the model cannot be loaded, warn and ask whether to run the OpenCV fallback.

## 8. Computer vision

### 8.1 Camera and calibration

- **Camera Manager** runs in its own thread and always keeps the latest frame; other modules get frames through it. Lock exposure, white balance and focus. Detect lost frames and reopen. Store the camera by device name, not just index; the user confirms with a preview. Scan for cameras only in INIT, ERROR_RECOVER, or when the dialog is open, never while the robot is running.
- **Intrinsics:** checkerboard (`vision.calibration.intrinsics`: pattern, square size, at least `min_poses` poses that differ by `min_pose_change_px`, accepted up to `max_rms_px`) from `vision/intrinsics.py`, saved to calibration.json under `intrinsics` next to the board corners. **Undistortion:** `vision/undistort.py` builds the maps once (`cv2.initUndistortRectifyMap`, new camera matrix = the measured one) and `VisionStation.latest()` undistorts every frame (`cv2.remap`, one undistortion per frame shared by the GUI and the vision thread) before the camera view, the corner clicks, the homography, YOLO and the OpenCV fallback see it; `latest_raw()` keeps the raw frame, which is what the checkerboard poses of the intrinsics are taken on. The intrinsics are re-read when the calibration file changes. No intrinsics (or an unusable part) = no undistortion and a warning, frames stay raw. A frame of another size than the intrinsics is scaled when the aspect ratio is the same, otherwise the raw frame is still shown (error logged, `undistort_id` None) but `VisionStation.observe` and the Move Detector refuse it, and the Calibration tab refuses corner clicks on it: the detector never works on an image other than the one the corners were clicked on. The board corners are clicked on the undistorted image and the file records `intrinsics_id` (fingerprint of the intrinsics; absent = raw image); `VisionStation.set_calibration` / `load_calibration` refuse corners picked on another image (`board_mismatch`: old raw corners after intrinsics appear, other intrinsics, intrinsics gone), so the four corners must be clicked again. The Calibration tab clears the corners when new intrinsics are saved. The empty-board image is saved as displayed (undistorted): recapture it after changing the intrinsics.
- **Homography:** four board corners, `cv2.warpPerspective`, 8×8 grid.
- **Board-to-robot mapping:** take the gripper to the true centre of four corner squares (a1, h1, h8, a8) to fit the transform from board squares to robot mm; the result goes into the CorrectionMap (section 6.5), where it is refined square by square.
- **Empty-square reference image** for the OpenCV fallback.
- Camera looks down obliquely at 45°–60°, 1080p, 30 fps, with even LED lighting. The arm must be at the park position outside the camera view before the verification image is taken.

### 8.2 YOLO26 (primary detector)

- **14 classes, in this exact order in classes.yaml:** 12 piece types (P, N, B, R, Q, K for each color), `hand`, `robot_gripper`. The last two support the veto mechanism.
- **Square assignment:** take the bottom-center point of the bounding box (the piece's foot) and pass it through the homography. Do not use the box center, because tall pieces would shift into a neighboring square. If a square has several detections, keep the highest confidence.
- **Training data:** about 1000–2000 images of the actual board, using the exact piece set, all 12 types, many positions, partial occlusion by hand and gripper, varying light. Auto-label by placing positions generated from FEN by python-chess and projecting back through the inverse homography. Fine-tune from COCO weights.
- **Model loading:** choose from data/models/yolo/ or browse for a .pt/.onnx file. Verify classes.yaml has all 14 classes in order; on error keep the old model and report. Switch models only in IDLE, PAUSED or SETUP_CHECK.
- **Evaluation:** by the rate of correctly recognized moves over many test games, not mAP alone.

### 8.3 Move Detector

Uses the position as the signal; motion is only used to discard bad frames. Active only in WAIT_HUMAN.

1. Each frame: compute the expected grid for the current position (not yet moved) and for every legal move (about 20–40 hypotheses), and score matching squares (correct piece type and color) against the observed grid from YOLO. Low-confidence squares (occluded, piece lifted) are excluded from the score rather than counted as wrong.
2. Acceptance: best score reaches a threshold (for example ≥ 62/64 over trusted squares); the squares that differ between the best hypothesis and the unmoved position (2–4 squares) must match exactly; the score beats the second-best hypothesis by a safety margin.
3. N-frame stability: the same move recognized continuously for about 1 second (for example 15 frames); a frame with a different move resets the counter to 0.
4. Veto: a human hand in the board area (class `hand`) resets the stability counter.
5. Special cases: lifting a piece and putting it back is not a move; promotion takes the new piece type from YOLO, defaulting to Queen if uncertain and asking the user to choose in the GUI; warn if nothing matches for 10 seconds; always provide a manual confirm button.

### 8.4 OpenCV fallback

After homography, crop the center of each square (skip the border) and compare with the reference image to see if the square is occupied, then check the brightness of the top of the piece to tell white from black. It cannot tell piece types: Move Detector compares only empty/white/black, promotion defaults to Queen, and VERIFY cannot check piece types.

## 9. Chess engine

Stockfish over UCI with python-chess. Always query with the FEN from GameState so nothing drifts if the engine process restarts. If the engine does not answer within the time limit, restart it and reload the FEN. Config lives in the `engine` section of config/settings.yaml (path, answer margin, restarts, the five modes); a new mode takes effect from the next engine move. Internal keys are English; display names are Vietnamese (section 11).

| # | Key | Display (Vietnamese) | Stockfish config | Think time |
| --- | --- | --- | --- | --- |
| 1 | beginner | Tập sự | Skill Level 0, depth ≤ 2 | 0.2 s |
| 2 | amateur | Nghiệp dư | UCI_LimitStrength on, UCI_Elo ≈ 1400 | 0.5 s |
| 3 | player | Kỳ thủ | UCI_Elo ≈ 1800 | 1 s |
| 4 | master | Đại sư | UCI_Elo ≈ 2400 | 2 s |
| 5 | grandmaster | Chiến thần | Limit off, full strength | 3 s |

Values are starting points; tune with real players. In Stockfish 16 and later UCI_Elo ranges from 1320 to 3190, so the beginner level must use Skill Level and depth.

## 10. ESP32 firmware

### 10.1 Architecture

PlatformIO, C++, FreeRTOS with several tasks, FastAccelStepper library.

| Task | Responsibility |
| --- | --- |
| serial_cmd | Read lines, parse commands, reply ok / error, push commands into the queue |
| motion | Take commands from the queue, generate joint pulses via FastAccelStepper, synchronize both joints to finish together |
| zaxis | Raise/lower Z by PWM, timeout, state TOP / BOTTOM / MID |
| sensors | Read ADS1115 (A0, A1, A2), average several samples, compute r and angle, detect SENSOR_FAULT |
| safety | Heartbeat watchdog, ESTOP flag, highest priority |

### 10.2 Mandatory requirements

- **Boot:** at the very start of setup(), drive the two TB6600 ENA pins HIGH (driver enabled, so the joints hold position; floating pins also enable the drivers) and drive the Z motor pins (L298 ENA, IN1, IN2) LOW so Z is off. Emit no pulses before a command arrives.
- **FastAccelStepper (pinned to 0.33.14 in platformio.ini):** `setAutoEnable(false)` on both joints, and the ENA pins are never given to the library (no `setEnablePin()`: see section 4.3); the firmware drives them, and only ENABLE / DISABLE (and the boot levels) change them. ESTOP, DISABLE and RESET stop the pulses with `forceStop()` (no deceleration ramp); the heartbeat timeout and a SENSOR_FAULT decelerate with `stopMove()`. The joint step origin of HOME is set with `setCurrentPosition()` while both joints are at standstill. The DIR opto is slow, so the direction-change delay of `motion.direction_change_delay_us` is passed to `setDirectionPin()`.
- **PWM:** LEDC for the Z motor (about 10 kHz) and the servo (50 Hz) use separate channels and timers that do not collide.
- **Gripper servo (stage 4b-2 S3).** The servo signal pin is driven LOW at boot (with the other output pins, first thing in setup()) and is NOT attached to LEDC: no pulse reaches the servo until the first accepted GRIP, so it does not twitch at power-up. The first GRIP sets the servo's own LEDC channel up (`electrical.servo.ledc_channel`, `pwm_frequency_hz`, `pwm_resolution_bits`), loads the duty of the wanted angle into it and only then attaches the pin, so the very first pulse already has the right width. Later GRIPs only change the duty. The pulse is `pulse_at_0_deg_us + (pulse_at_180_deg_us - pulse_at_0_deg_us) × S / 180`, as LEDC ticks of `2^pwm_resolution_bits` per period, rounded to the nearest tick; S outside `angle_min_deg` … `angle_max_deg` is `error:2` (check 2), so the pulse never leaves the two pulse limits. ESTOP, a heartbeat timeout and DISABLE leave the servo where it is.
- **Sensors (stage 4b-3 S4):** see section 4.3. The ADS1115 is polled from the main loop (one register access per pass); a bad reading or a silent chip is `!alarm:SENSOR_FAULT`, a controlled stop with the drivers left enabled and homing mandatory. No safety rule lives only on the PC: the fault is detected and acted on in the firmware. The stop applies while the arm is homed or a HOME runs, because only then does anything depend on the sensors; with the arm not homed and no HOME the fault is latched and reported once but stops nothing, so a JOG (the manual control, section 5.1) is independent of the sensors. HOME stays refused until RESET clears the fault.
- **Z axis:** ZUP runs until limit #1 triggers; ZDOWN runs until limit #2 triggers. A limit switch stops the motor inside the interrupt (PWM = 0, brake). Moderate PWM, ramped up, eased near the end of travel. A ZUP or ZDOWN against the running move brakes Z and waits `electrical.z_axis.reverse_settle_ms` before the motor is driven the other way (section 5.1, "Z reversal"); a command in the same direction does not restart the motor. On timeout stop and send `!alarm:Z_TIMEOUT` (the timeout runs from the moment the motor is driven). `LIMIT_Z` when both switches are active, or when Z is at TOP and the top switch releases without a command.
  Stage 4b-1 S2 implements it as follows (all values are settings: `electrical.z_axis.*`, `electrical.limit_switches.*`):
  * **Drive.** L298 IN1 = raise, IN2 = lower, ENA = one LEDC channel with its own timer (not the servo's). The duty starts at `duty_start_percent`, ramps linearly to `duty_peak_percent` over `duty_ramp_ms`, and drops to `duty_eased_percent` once the move has run `ease_after_travel_percent` of `full_travel_ms`. **Braking** is electric: ENA fully on with IN1 equal IN2. Off (boot) is every L298 pin LOW (coasting). After a stop the brake is held until the next Z command.
  * **Limit switches.** Normally closed: a pressed switch and a broken wire both read actuated (pin LOW). A change on either pin raises an interrupt which, if the motor is being driven towards that switch (or both read actuated), makes IN1 equal IN2 at once (no LEDC call and no Serial output in the interrupt); the next loop pass confirms the stop, leaves ENA fully on, and sends `done` once the switch has been actuated for `debounce_ms` without a break. A reading that stops the motor but is not confirmed within the move ends in `!alarm:Z_TIMEOUT` at the timeout (the motor stays braked): the PC always gets a definite answer.
  * **State.** TOP = top switch actuated (debounced) and not the bottom one; BOTTOM likewise; otherwise MID. At power-up it is MID until a switch has been actuated for the whole debounce window. MOVE needs TOP (check 4), also with the bench setting.
  * **Timeout.** `timeout_factor` × `full_travel_ms` from the moment the motor is driven (the command, or the end of the reversal settle time). On timeout Z is braked, `!alarm:Z_TIMEOUT` is sent once, the alarm is latched and homing becomes mandatory; it is not an ESTOP.
  * **LIMIT_Z** is an emergency stop: joints and Z stop at once, the queue is cleared, the ESTOP flag is set (drivers stay enabled), the alarm answer is `!alarm:LIMIT_Z` only, and it is reported once until RESET. The release of TOP is expected while a ZDOWN runs and for one debounce window after it, so a ZSTOP or ESTOP right after a ZDOWN is not a LIMIT_Z.
  * **Who stops Z.** ZSTOP, ESTOP, RESET and the heartbeat timeout brake it; DISABLE does not (SPEC 5.1). A Z move is not refused while the joints move: that is the PC's rule (section 5.3).
- **Heartbeat:** if PING is missing beyond the threshold, decelerate both joints in a controlled way, stop and brake Z, **keep drivers enabled** (releasing the motors can collapse the arm and drop Z), wait for the PC to reconnect and re-home.
  Stage 4b-4 S5 implements it in the firmware: the first PING arms the watchdog (before it nothing is watched, so a bench session that never pings is not stopped); when `timeouts.heartbeat_timeout_ms` passes without a PING the firmware does a **controlled stop**: both joints decelerate with `stopMove` (no abrupt stop), the motion queue is cleared, Z is braked, a pending `done` is cancelled, a running HOME is aborted, the drivers stay enabled, the servo stays where it is, `HB_TIMEOUT` is latched (homing mandatory, the homed flag is cleared) and `!alarm:HB_TIMEOUT` is sent once. It is **not** an ESTOP: no ESTOP flag, ENABLE and the other commands keep working, and a command that needs the arm homed is `error:4` until the PC homes it again. The expiry disarms the watchdog (one alarm per silence); the next PING arms it again. RESET clears the latched alarm.
- **ESTOP:** stop joint pulses (short deceleration if moving fast; stop at once if triggered by a hardware button or LIMIT_Z), stop and brake Z, keep drivers enabled, set the ESTOP flag. DISABLE only when the user commands a shutdown or a driver reports over-temperature or over-current. While the flag is set only POS, INFO, PING, ZSTOP, ESTOP, RESET and DISABLE are accepted; every other command, including ENABLE, is `error:5`, and ENABLE works again after RESET. A repeated ESTOP while already in ESTOP is accepted and harmless.
- **Homing:** Z first (raise slowly until limit #1), then both joints using the AS5600 angle. Every MOVE is rejected with error:4 until homed (after the error:6 check of section 5.2). HOME needs the drivers enabled when it moves the joints and never enables them itself.
  Stage 4b-4 S5 implements it as follows (all values are settings): **Z part**: Z is raised at the constant duty `electrical.z_axis.home_duty_percent` (no ramp, no easing: "slowly"), by the reversal rule (section 5.1, "Z reversal") when it replaces a running lowering move, until the top switch is debounced as actuated; it times out after `home_timeout_factor` × `full_travel_ms` (counted from the moment the motor is driven) with `!alarm:Z_TIMEOUT` (no done, not homed). With Z already at TOP this part is over at once. **Joint part**: no joint is moved. The firmware waits until both joints are at rest and until the sensors have published a fresh averaged reading taken after that moment (the readings of `average_samples` scans that were already in flight are not used), then sets each joint's step counter, as if the arm had always been there, to the step count of its measured angle (`SA`, `SB` of section 4.3; `setCurrentPosition`), so afterwards `NA`/`NB` are absolute and lost steps are forgotten. The joint part cannot hang: it gives up after `motion.home_joints_timeout_ms` (counted from the end of the Z part) with `!alarm:SENSOR_FAULT`, a controlled stop with no `done`. Just before it sets the homed flag it checks once more that Z is at TOP and still; if not, there is no `done` and no flag, only an emergency stop and `!alarm:LIMIT_Z`. Only then is the homed flag set and `done` sent, once. The homed flag needs both parts: `HOME Z` and `HOME AB` alone do not set it; a HOME with no argument (or with both flags) does. **Aborts**: ZSTOP, a new ZUP or ZDOWN, DISABLE (joint part), ESTOP, RESET, an alarm and the heartbeat timeout abort a running HOME: no done, homing stays mandatory. Every alarm makes homing mandatory. DISABLE clears the homed flag, so homing is mandatory after it as well; during a running HOME it aborts the joint part without a done, and it clears the whole motion queue (sections 5.1 and 5.2).
- **Bench setting.** `motion.bench_move_without_homing` (default `false`, BENCH ONLY) skips the homed part of check 4 so that a MOVE can be tried on the bench before HOME exists. It changes nothing else: the checks 1, 2, 5, 6 and 3 and the Z-at-TOP part of check 4 still apply. The firmware, the simulator and the wire-compat bench scripts all honour it. Leave it `false` for any real use.
- **Joint motion (stage 4b-1).** MOVE converts each angle to whole steps (`200 × microstepping × gear ratio / 360` per degree, from settings), both joints start together and run for the same time (the speed F is that of the joint with the larger travel; the other is scaled down), with the acceleration of ACCEL. Steps are absolute, counted from power-up. A full queue is `error:3`; a MOVE the board cannot start is an ESTOP. The running MOVE counts as one entry of the queue until it has finished. The heartbeat rule of this section is enforced since stage 4b-4 S5 (see Heartbeat above).
- **External pull-downs on D34 / D35,** and 5–10 ms debounce in firmware.

### 10.3 Configuration of the firmware

Every pin and every tunable of the firmware (baud rate, buffer sizes, queue depth, heartbeat timeout, Z timeout factor, debounce, PWM, servo pulses, motion limits, sensor fault thresholds) is a key of config/settings.yaml (section 4). The firmware never holds a number of its own:

- **include/pins.h and include/config.h are GENERATED** from config/settings.yaml by `python -m tools.gen_firmware_config` (or `python -m tools.gen_all`, which also writes docs/CONFIG_REFERENCE.md). Each starts with a "GENERATED, do not edit" banner and keeps one `constexpr` per value, preceded by its settings key, the comment written next to it in settings.yaml and an `ASSUMED` line when the key is listed under `assumed`. The generated files are committed. Do not edit them by hand and do not add a constant to them: add the key to settings.yaml and to the table in tools/gen_firmware_config.py.
- **A `null` value is written as 0** and must never be used by accident: the stage that needs it (for example `kZFullTravelMs`, `kMaxSpeedDegPerS`) refuses to run until the key has a value.
- **Drift is a test failure.** tests/test_generated_files.py regenerates both headers in memory and fails when a committed one differs from settings.yaml. After editing settings.yaml, run `python -m tools.gen_all` and commit the headers.
- **include/protocol.h is not generated:** the protocol words are declared once there and in config/protocol_commands.py (rule 6).
- **platformio.ini** keeps the PlatformIO package pins (exact versions) and `monitor_speed`, which repeats `serial.baud`; a test checks they are equal. Other firmware sources may include only pins.h, config.h and protocol.h for values; a scan (tests/test_no_hardcoded_constants.py) fails on a tunable literal in src/ and lib/chessbot_core/src/.
- **Every assumed key must exist in settings.yaml.** This replaces the older rule that an ASSUMED constant must be listed: the list is the `assumed:` key of settings.yaml, and the header comment is generated from it.
- **Build and host checks** (the host checks do not compile for the ESP32): `bash firmware/tools/run_host_tests.sh`, `pio test -e native`; the ESP32 build is `cd firmware && pio run -e esp32dev` (needs PlatformIO 6.2.0 and network access for the pinned packages). **Status:** `pio run -e esp32dev` has been run by the owner and the firmware builds with the pinned packages of `platformio.ini` (platform, framework and FastAccelStepper pins are therefore good for the build). Flashing and the bench results are not recorded here yet: use section 14 and `firmware/BENCH_CHECKLIST.md`.

## 11. Desktop GUI (PySide6) and Vietnamese UI strings

### 11.1 Behavior

- Four tabs: Play, Log, Calibration, Maintenance. The Play tab has three areas: left is the virtual chessboard (drawn from GameState, never from the camera), middle is the camera view with diagnostic overlays, right is a single control widget (camera selection, model selection, YOLO on/off switch, play mode, side, Start, Pause/Resume, New game, Confirm, Resync, move list, Emergency Stop).
- **Which button is enabled in which phase is decided by the FSM;** the GUI only enables or disables buttons based on the state received from the Event Bus. The controls that have no FSM trigger behind them (YOLO model, camera, side, engine mode, manual robot actions) follow selection sets that live in `core/fsm.py` too (`MODEL_SWITCH_STATES`, `CAMERA_SELECT_STATES`, `SIDE_SELECT_STATES`, `MODE_SELECT_STATES`, `MAINTENANCE_STATES`), so one place says so. They are decisions where this SPEC was not exact: the camera may be chosen where neither the arm nor the Move Detector uses it; the side before and between games; the engine mode wherever the engine is not mid-move (a new mode takes effect from the next engine move). The Emergency Stop button is always visible and always clickable.
- Results from the camera, vision, engine and Robot Commander threads reach the UI through queued Signal/Slot; the camera view only takes the newest frame. A frozen GUI does not stop the robot by itself: the PINGs come from the Robot Commander's own thread, so the ESP32 heartbeat watchdog (section 10.2, a software timer in `loop()`, not a hardware watchdog) only fires when the whole PC side or the USB link goes silent. A frozen GUI also cannot deliver its Emergency Stop button: the stop that needs no PC is the physical emergency-stop button of the machine, which cuts the 24 V motor supply (section 14).
- Settings tab (`gui/settings_tab.py`, file work in `utils/settings_editor.py`): edits config/settings.yaml while the program runs, in three groups. **Important keys:** every `commander.*` and `link.*` key (mostly null: the Robot Commander is not built while they are) and `serial.port` (saved in config/local.yaml). **Hardware:** `geometry.*` (l, m, n, k, square, border, ...), `grasp.*` and `layout.*`. **Firmware keys:** every key a firmware header is generated from (`firmware_constants()` of tools/gen_firmware_config.py), soft-locked: the group is read-only until the operator unlocks it, because a new value reaches the ESP32 only after `python -m tools.gen_all`, a build and a flash. A value is typed as one line of YAML (`null`, `12.5`, `[1, 2]`); a row has a "confirmed on the hardware" box that takes the key out of `assumed:`. "Save" first checks the draft with the loader the program starts with (a draft the loader refuses is never written), writes settings.yaml as text (comments kept, previous file beside it as `.bak`), runs the generators (a copy of the file elsewhere generates nothing) and publishes `SettingsChanged`; the owner answers `SettingsApplied`. Saving is possible only while the FSM is idle. The owner then builds the Move Planner again and drops the Commander and the link, which are built again from the new `commander` / `link` / `serial` values on the next use (the new Commander is not homed, and every game starts with homing). Camera, engine and the GUI's own sizes keep their values until the program restarts.
- **Firmware must match the configuration.** On every connect and every connection check the owner sends `INFO` and compares `FW=` with `firmware.version` and `PROTO=` with `PROTOCOL_VERSION` (`hardware/firmware_check.py`, `RobotCommander.check_firmware`). A mismatch publishes `FirmwareChecked(ok=False)`, the link is dropped and the states that need the robot raise `HB_TIMEOUT` with the reason in the log; the Maintenance tab shows the ESP32 as "wrong firmware version". The firmware reports only these two tokens, so a changed firmware key is detected only when `firmware.version` is bumped with it (the Settings tab asks for that).
- Calibration tab: camera intrinsics (capture poses from the live camera, compute, save), four board corners, empty-square image, board-to-robot mapping (four-corner wizard on the arm), k and b of the two AS5600 sensors, homing. Maintenance tab: per-square offsets (go to a square, nudge, save, clear, table of the saved offsets), and jog the robot when the FSM is idle (`RobotCommander.jog_joint`: a joint moves by the step from the commanded angle at `commander.jog_speed_deg_s`; refused before anything is sent when the arm is not homed, Z is not at TOP, a joint disagrees with its AS5600 by more than `commander.start_tolerance_deg`, `motion.joint_limits` are null or the target is outside them; `RobotCommander.jog_z`: Z has only TOP and BOTTOM, so a positive step raises it and a negative one lowers it, and raising needs no homing; the owner refuses a step larger than the Maintenance tab offers), reset CorrectionMap, back up and restore calibration (the whole file, board and intrinsics), check connections.
- Manual tab (`gui/manual_tab.py`): drives the parts of the arm one by one while the FSM is idle (`jog_enabled`). **Steppers:** `-` / `+` by the chosen step (`RobotCommander.jog_joint`) and "go to" an absolute angle (`RobotCommander.move_joints_to`), both with the checks of a jog (homed, Z at TOP, AS5600 agrees, `motion.joint_limits` configured and respected, `commander.jog_speed_deg_s`). **Z motor:** up, down (whole travel, `jog_z`) and Stop (`RobotCommander.stop_z`, a `ZSTOP` that is not queued behind the Z move it stops: the waiting jog ends with `OperationAbortedError` and no done is owed, because the firmware cancels it). **Servo:** `GRIP S=` to an angle inside `electrical.servo.angle_min_deg` .. `angle_max_deg` (`RobotCommander.grip`), plus an "Open" preset (`grasp.open_deg`); no homing or Z check, since the firmware needs none. **Drivers:** `ENABLE` (after a `RESET` when one is owed, `enable_drivers`) and `DISABLE` (asks first: the homing is lost). The tab only publishes `ManualRequest`; the owner answers with `ManualDone` and `ManualPosition` (the `POS` after the action, shown in the tab). It adds no setting: the steps are `gui.maintenance.jog_steps_deg`.
- Minimum window 1280×720, scales with the window, supports high-DPI, styling centralized in utils/theme.py (QSS).

### 11.2 Vietnamese string rules

- **All user-visible text is Vietnamese** and is defined only in `desktop_app/gui/strings_vi.py`, as a dictionary keyed by stable English IDs (for example `state.WAIT_HUMAN`, `alarm.LIMIT_Z`, `button.start`).
- Internal values (FSM state names, alarm codes, engine mode keys, protocol text, config keys, log messages) stay English. Only the GUI layer maps an ID to Vietnamese.
- Use UTF-8 everywhere. Make sure the chosen font renders Vietnamese diacritics correctly.
- **Tests:** (1) every FSM state, alarm code and engine mode key has a Vietnamese string, with no missing keys; (2) a grep-style test confirms no Vietnamese characters appear outside strings_vi.py and the docs.
- The strings below are defaults taken from the architecture document or proposed here; the owner may reword them.

### 11.3 Strings: tabs, controls, sides, pieces

| ID | Vietnamese |
| --- | --- |
| tab.play | Chơi |
| tab.log | Nhật ký |
| tab.calibration | Hiệu chỉnh |
| tab.maintenance | Bảo trì |
| tab.manual | Thủ công |
| button.start | Bắt đầu |
| button.pause | Tạm dừng |
| button.resume | Tiếp tục |
| button.new_game | Ván mới |
| button.confirm | Xác nhận |
| button.resync | Đồng bộ lại |
| button.retry | Thử lại |
| button.rehome | Homing lại |
| button.cancel | Hủy |
| button.save_pgn | Lưu PGN |
| button.quit | Thoát |
| button.estop | Dừng khẩn cấp |
| button.refresh | Làm mới |
| button.connect / button.disconnect | Kết nối / Ngắt |
| button.browse | Duyệt… |
| label.camera | Camera |
| label.model | Mô hình |
| label.yolo_switch | Bật/Tắt YOLO |
| label.side | Chọn màu quân |
| label.mode | Chế độ chơi |
| label.status | Trạng thái |
| label.moves | Nước đi |
| label.captured | Quân bị ăn |
| side.white / side.black | Trắng / Đen |
| piece.K / Q / R / B / N / P | Vua / Hậu / Xe / Tượng / Mã / Tốt |
| mode.beginner / amateur / player / master / grandmaster | Tập sự / Nghiệp dư / Kỳ thủ / Đại sư / Chiến thần |

### 11.4 Strings: FSM states, alarms, messages

| ID | Vietnamese |
| --- | --- |
| state.IDLE | Chương trình đang tắt |
| state.INIT | Đang kết nối ESP32, camera, engine... |
| state.CALIBRATE / state.HOMING | Đang kiểm tra hiệu chỉnh và homing |
| state.SETUP_CHECK | Kiểm tra thế cờ ban đầu |
| state.WAIT_HUMAN | Đến lượt bạn |
| state.ENGINE_THINK / state.PLAN | Máy đang nghĩ |
| state.ROBOT_EXEC | Robot đang đi quân |
| state.VERIFY | Đang kiểm tra thế cờ |
| state.PAUSED | Đã tạm dừng |
| state.ERROR_RECOVER | Có lỗi, cần xử lý |
| state.GAME_OVER | Ván cờ kết thúc |
| alarm.ESTOP | Đã dừng khẩn cấp |
| alarm.LIMIT_Z | Lỗi công tắc hành trình trục Z |
| alarm.Z_TIMEOUT | Trục Z quá thời gian, kiểm tra cơ khí |
| alarm.SENSOR_FAULT | Lỗi cảm biến góc, kiểm tra nam châm và dây |
| alarm.HB_TIMEOUT | Mất kết nối với ESP32 |
| alarm.STEP_LOSS | Động cơ mất bước, cần homing lại |
| msg.camera_lost | Mất tín hiệu camera |
| msg.illegal_move | Nước đi không hợp lệ hoặc quân đặt lệch |
| msg.engine_restart | Engine không phản hồi, đang khởi động lại |
| msg.model_load_error | Không nạp được mô hình YOLO |
| msg.ask_fallback | Chạy lớp dự phòng OpenCV? |
| msg.piece_uncertain | Không chắc loại quân, vui lòng xác nhận |
| msg.choose_promotion | Chọn quân phong cấp |
| msg.resume_or_new | Tiếp tục ván dở hay bắt đầu ván mới? |
| result.checkmate | Chiếu hết |
| result.draw | Hòa |
| result.stalemate | Hết nước đi (hòa) |
| result.white_wins / result.black_wins | Trắng thắng / Đen thắng |

## 12. Phased build plan (vibe coding)

For each phase: give the AI one prompt, have it write tests first or together with the code, run the tests, then commit. Always end a prompt with: Consult docs/SPEC.md, do not change hardware constants, and ask me when you meet a [TO CONFIRM] item.

### Phase 0: Project skeleton

- **Work:** create the directory layout (section 3), load config/settings.yaml, Event Bus, logging, pytest.
- **Done when:** `pytest` runs; a test proves core/ does not import gui/; settings.yaml holds every changeable value from section 4.
- **Prompt:** Create the project skeleton following sections 3 and 4 of the SPEC. Write a typed config loader, an Event Bus built on Qt signals, and a test proving core/ never imports gui/.

### Phase 1: Kinematics

- **Work:** five_bar.py (FK, IK, Jacobian, μ), dimension.py (square centers, workspace), trajectory.py.
- **Done when:** the section 6.2 test vectors pass, FK(IK(P)) = P on all 64 squares, smallest μ is about 26°, and trajectories report an error before sending when a point is out of workspace.
- **Prompt:** Implement the five-bar kinematics from section 6 as pure NumPy with no Qt or serial dependency. Write tests using the four vectors in the table and sweep all 64 squares.

### Phase 2: GameState, engine, FSM (simulated run)

- **Work:** game_state.py, engine.py (Stockfish, 5 modes), fsm.py, move_planner.py (pick-and-place chains including capture, en passant, castling, promotion).
- **Done when:** a full game plays on the console (user types moves, engine replies, Move Planner prints command chains); special moves are tested; recovery of pending_move after a mid-move shutdown is tested.
- **Prompt:** Build GameState, engine and FSM per sections 7 and 9. Do not connect camera or robot yet; use stubs. Write a test for every transition in the state table and for the pause rules.

### Phase 3: Protocol, Robot Commander, ESP32 simulator

- **Work:** protocol.py + protocol_commands.py, serial_link.py, robot_commander.py, esp32_simulator.py (models joint state, Z, the queue, queue full, heartbeat).
- **Done when:** the whole pick-and-place chain runs through the simulator; ESTOP, LIMIT_Z, Z_TIMEOUT, SENSOR_FAULT and a lost connection can be simulated; the FSM enters ERROR_RECOVER correctly.
- **Prompt:** Implement the protocol in section 5 and the Robot Commander. Write esp32_simulator.py speaking the exact protocol over a virtual port pair. Add end-to-end tests: FSM to Move Planner to Commander to simulator.

### Phase 4: Firmware and no-load bench test

- **Work:** firmware per section 10. Bring-up order on hardware: INFO/PING, then ENA (correct polarity), then each motor slowly, then Z limit switches by hand, then Z with timeout, then servo, then ADS1115, then homing, then heartbeat, then ESTOP.
- **Done when:** each step is verifiable with real Serial commands; cutting a limit-switch wire stops Z; unplugging USB makes the ESP32 stop safely.
- **Prompt:** Write the PlatformIO ESP32 firmware per section 10, starting with INFO, PING and ENABLE/DISABLE only. Add one feature at a time and document how to verify it with Serial commands.

- **Status:** the firmware (stages 4a to 4b-4: parser, queue, joint motion, Z axis, servo, ADS1115 and AS5600 reading, homing, heartbeat, ESTOP) is written, passes its host tests (`firmware/tools/run_host_tests.sh`) and now also **builds for the ESP32** (`pio run -e esp32dev`). Still open: the no-load bench test on the real board (section 14), and the optional hardware watchdog.

### Phase 5: Mechanical calibration

- **Work:** calibrate k and b of both AS5600 sensors (move each joint to two known angles, read r, solve k and b); board-to-robot mapping; measure trajectory straightness and vibration; measure the Z timeout; initial CorrectionMap.
- **Done when:** the gripper touches the square center at the four corners and all 64 squares with an acceptable error (a small fraction of the 31 mm square); the lost-step threshold is set from the measured standard deviation.

### Phase 6: Vision

- **Status (software part):** `observation.py`, `move_detector.py`, `calibration.py` (homography, square assignment, rectify), `yolo_detector.py` (class contract, detections to grid, Ultralytics backend), `opencv_fallback.py` and `camera_manager.py` are built and tested without a camera or a model (`vision` in settings.yaml; every threshold is `assumed`). `intrinsics.py` (checkerboard poses, calibration, saved in calibration.json; operated from the Calibration tab) is built and tested on synthetic boards. Done since this status was first written: resolving a camera by device name (`gui/camera_directory.py`, from Qt's device list), wiring the detector into the FSM (`VisionStation` gets `Fsm.move_detector_enabled` as `may_detect`; `HardwareOwner._on_detected_move` sends `HUMAN_MOVE`) and the VERIFY comparison by piece type (`trusted_mismatches` uses `SquareObservation.matches`). Still open: running the intrinsics with the real camera, trying the undistortion with the real lens (the pipeline applies the intrinsics now; untested on a camera), the auto-labeling workflow, recorded-game evaluation of the recognition rate, and **the class list of `data/models/yolo/weights.pt`**: that file was trained with Ultralytics 8.4.55 from `yolo26n.pt` and has 12 classes in alphabetical order named `black_bishop`, `black_king`, ... `white_rook`, while the contract of section 8.2 (and `classes.yaml`) is 14 classes `P N B R Q K p n b r q k hand robot_gripper`. `check_class_names` refuses such a model (`ModelError`, the OpenCV fallback is offered instead). The fix is a retrain with the 14 classes (the `hand` and `robot_gripper` vetoes are part of the design, so a 12-class model cannot be mapped onto it without losing them); do not weaken `check_class_names`.
- **Work:** camera_manager.py, calibration.py, image capture and auto-labeling workflow, YOLO26 training, yolo_detector.py, move_detector.py, opencv_fallback.py.
- **Done when:** Move Detector recognizes moves correctly on recorded videos of many games (including captures, castling and promotion) without the robot; the target recognition rate is reached.
- **Prompt:** Implement Move Detector per section 8.3 with a fake observed grid as input (no real YOLO). Test: lift and put back, occluded squares, two close hypotheses, promotion.

### Phase 7: GUI

- **Work:** gui/ per section 11, wired through the Event Bus, with all text from strings_vi.py.
- **Done when:** each FSM state shows the right set of enabled buttons; Emergency Stop is always clickable; pytest-qt checks button enabling per FSM state; the two string tests from section 11.2 pass.
- **Status:** `gui/` is built and tested with pytest-qt (offscreen): Play, Log, Calibration, Maintenance and Settings tabs, `strings_vi.py`, `button_policy.py` (reads the FSM tables and selection sets, checked against `Fsm.can_accept`), `utils/theme.py`, the `gui` section of settings.yaml. The GUI reaches the rest of the program only through the Event Bus (`gui/bridge.py`); the requests it adds are in `core/ui_requests.py`, and `Fsm` now also publishes `FsmStatus` (pause pending, homing required, ...) and `AlarmRaised` (the FSM accepted an alarm; published just before the `StateChanged` it causes, for the phase 8 owner of the hardware). The window does not wait for it: it shows the alarm text from the `ALARM` request itself, so an Emergency Stop is acknowledged even in IDLE, where the FSM refuses it. `GameUpdated` also names the captured piece (`captured`, a python-chess symbol or `None`). The Emergency Stop sits in the main window header so it is visible on every tab; it publishes `EmergencyStopRequest` (for the hardware owner) and `ALARM ESTOP` (for the FSM). `python -m desktop_app.main --gui --demo` plays a whole game against `session.py`, a stub robot/camera/engine. The real hardware owner (camera manager, detector, Robot Commander) is connected to these requests in phase 8 (`hardware_owner.py`). The calibration steps that need the real camera and arm (`IntrinsicsPanel`, `MappingPanel`) are built and tested without hardware; still open: trying them on the real camera and arm. Works without the robot: the four board corners clicked on the camera image, and the frame on screen saved as the empty-board image (`vision.calibration.empty_file`, next to the calibration file; the OpenCV fallback rectifies it into its empty-square reference once phase 8 loads it), and the CorrectionMap reset.

### Phase 8: Integration and safety testing

- **Work:** play many real games; deliberately inject faults: unplug USB, cover the camera, ESTOP mid-move, abrupt shutdown then reload, dropped piece, lighting change.
- **Status (part 1, the hardware owner):** `hardware_owner.py` (`HardwareOwner`) does the work of every FSM state with the real parts, in place of `session.py`, and `vision_station.py` (`VisionStation`) is its camera side: the Camera Manager, the observer (the YOLO detector, or the OpenCV fallback when the operator accepts it), the board calibration and the Move Detector thread. It is event driven: it listens to the state on the Event Bus, does the work of that state and reports the outcome with a trigger; the GUI reaches it only through the bus (`core/ui_requests.py`). It runs one worker thread for all slow work (engine, homing, a chain, loading a model) and the vision station adds its own capture and vision threads. Every alarm reaches the FSM as an `FsmRequest(ALARM)`: the Robot Commander raises firmware alarms, a lost or out-of-sync link and a lost heartbeat itself; the owner raises `CAMERA_LOST` (only in the running states, otherwise the loss is only reported), `HB_TIMEOUT` when a state needs a robot that cannot be reached, and an emergency stop for an unexpected failure in a state that has no failure trigger. `EmergencyStopRequest` is handled in the publishing thread at once and reaches the ESP32 without waiting for the worker.
- **The robot is never invented:** the link is built on `serial.port` (`PySerialTransport`); a null `serial.port`, a null `link.write_timeout_ms`, a null value in `commander`, or a port that does not open leaves the robot unavailable, the states that need it raise `HB_TIMEOUT` and the log says what is missing. The link is connected at start-up and again when a state needs it (the Commander keeps listening and still demands homing after the alarm of the loss). The Commander's placeholder guard keeps refusing chains on a real port while `MovePlanner.placeholders()` is not empty.
- **Work of each state:** INIT asks resume or new when an unfinished game is saved (`ResumeOrNewAsked`), chooses the detector (the model of `vision.yolo.model_file`, or the OpenCV fallback offered through `ModelLoadFailed` / `UseFallbackRequest`; a refused fallback is `YOLO_OFF`), then needs a robot (else `HB_TIMEOUT`) and a chosen camera (else `CAMERA_LOST`). CALIBRATE loads the board calibration (missing: `YOLO_OFF`). HOMING is `RobotCommander.home` (a failure that is not already an alarm is an emergency stop). SETUP_CHECK looks at the board, publishes the suspect squares and, for a pending move, classifies what the camera shows as before, after or neither (`classify_pending`, SPEC 7.1): after means the move is committed. WAIT_HUMAN unlocks the Move Detector on the position before the move; it is locked again at once in every other state (rule 4), and without a camera or detector Confirm is the only way. COMMIT_HUMAN takes the first legal move offered by the detector or by Confirm (a promotion goes through `PromotionChoiceRequest`). ENGINE_THINK asks the engine with the FEN of GameState (`ENGINE_FAILED` on an error). PLAN uses the inventory of the zone ledger (`PLAN_FAILED` when it refuses). ROBOT_EXEC writes the slots the chain will fill to disk BEFORE the first command (`ZoneLedger.begin_chain`); a chain refused before anything was sent cancels them and is `EXEC_FAILED` with `arm_safe`, a Commander that is not ready (link down, not homed, arm not at the start point) is `EXEC_FAILED` without it. VERIFY parks the arm, then looks at the board: `vision.move_detector.stable_frames` fresh frames in a row, a hand over the board resets the count, the gripper still in view fails, at least `min_trusted_squares` squares must be trusted, and every trusted square (confidence of `vision.yolo.trusted_confidence`) must match the expected position. With no camera frame or no detector VERIFY fails: the chain is not trusted. A mismatch is `VERIFY_FAILED` with `arm_safe` and the suspect squares go to the GUI; on success the game is committed first and the zone ledger after it (a crash in between is caught up from the history). ERROR_RECOVER highlights what VERIFY found, else where the camera and the game disagree.
- **GUI requests:** the connection check and the maintenance homing run on the worker and only while the FSM is idle; the camera can be chosen only in `CAMERA_SELECT_STATES` and a model loaded only in `MODEL_SWITCH_STATES` (a refused model is reported with `ModelLoadFailed`). A jog step (`JogRequest`) and the CorrectionMap reset run on the worker too and only while the FSM is idle; both are answered with a `MaintenanceDone` (action `jog` or `reset_correction_map`, with a detail).
- **Running it:** `python -m desktop_app.main` opens the GUI on the hardware owner (`--gui` is still accepted; `--no-gui` only checks the settings and exits); `--demo` runs `session.py` with stubs. There is no `--sim` option: the owner is tested with the ESP32 simulator, a fake camera and a fake detector injected through its constructor (`link_factory`, `source_builder`, `backend_loader`, `fallback_builder`, `engine`), in `tests/test_hardware_owner.py`.
- **Jog (phase 8, part 2):** `RobotCommander.jog_joint(axis, delta_deg)` is one relative `MOVE` of one joint (`alpha` or `beta`) at `commander.jog_speed_deg_s` (a slow value, never above `motion.max_speed_deg_s`; `null` refuses jogging; listed under `assumed`). It is sent only when the arm is homed with the link up, Z is at TOP, the commanded and the AS5600 angle of each joint agree within `commander.start_tolerance_deg`, `motion.joint_limits` are configured (unlike a chain, a jog with null limits is refused: no planner has checked the point) and the target is inside them (inclusive). Nothing is sent when a check fails, and a refusal is not an alarm. The arm stays where the jog put it; the next chain refuses with `NotAtStartError` until it is back at the park point or homed again. The owner also refuses a step larger than the largest of `gui.maintenance.jog_steps_deg` (or `jog_z_steps_mm`) and a NaN. The firmware has no Z position, so `jog_z(up)` runs the whole travel to the limit switch (`ZUP` is allowed without homing: it is how the operator recovers; `ZDOWN` needs the homed arm), and the sign of a Z step picks the direction; its size is not a distance. A jog checks the limits of the joint box only, not that the target pose is a valid five-bar configuration.
- **CorrectionMap (phase 8, part 2):** section 6.5; the owner loads `correction_map.file` when it builds its planner and publishes the map at start and after every change. `HoverRequest(target, dx, dy)` (`RobotCommander.hover`, via `MovePlanner.plan_hover`: geometric centre plus draft, bound-checked, `park` takes no offset) and `SetOffsetsRequest(offsets, replace)` run on the worker and only while the FSM is idle; showing the map (`MaintenanceRequest` action `show_correction_map`) is allowed in any state. A hover leaves the arm off the park point: press park before the next chain, or the chain refuses with `NotAtStartError`.
- **Before the first run on real hardware (checked against the code, not on hardware):** the PC refuses to build the robot while any of these is `null` in `config/settings.yaml` (or `config/local.yaml` for the port): `serial.port`, `link.write_timeout_ms`, and in `commander` the keys `start_tolerance_deg`, `reply_timeout_ms`, `done_timeout_ms` (above the Z timeout), `send_timeout_ms`, `queue_retry_ms`, `queue_full_timeout_ms`; the camera needs `vision.camera.device_index` and a detector needs `vision.yolo.model_file` (see the class-list note in phase 6). **Starting values chosen for the first bench run** (proposals, not measurements; all stay listed under `assumed`, tune them on the hardware): `commander.start_tolerance_deg` 2.0 (above the AS5600 `system_error_deg` of 1.0 so a good joint is not refused, below `motion.step_loss_threshold_deg` of 3.0 so a lost step still is); `commander.reply_timeout_ms` 2000 and `commander.send_timeout_ms` 2000 (both above `link.reply_timeout_ms` of 1000, so the link resynchronises before the Commander gives up); `commander.done_timeout_ms` 20000 (above the worst HOME: `electrical.z_axis.home_timeout_factor` x `full_travel_ms` = 15000 ms for Z, plus `motion.home_joints_timeout_ms` of 3000 ms, plus a margin of 2000 ms; recompute it when `full_travel_ms` is measured); `commander.queue_retry_ms` 50; `commander.queue_full_timeout_ms` 5000 (far above the longest single MOVE); `link.write_timeout_ms` 500 (a 256-byte line takes about 22 ms at 115200 baud); `link.reconnect_interval_ms` 1000 and `link.reconnect_max_attempts` 10 (the ESP32 resets when the port is opened, so each attempt costs a few seconds; after a reconnect HOME is still required); `vision.camera.device_index` 0 (use 1 when the PC has a built-in camera that takes index 0). `simulator.home_joints_ms` 300, `simulator.initial_alpha_deg` 163.6 and `initial_beta_deg` 16.4 (the joint angles of the park point (0, 120) mm) only matter to the ESP32 simulator. Still `null` on purpose: `serial.port` (per machine, set it in `config/local.yaml` or in the Settings tab), `vision.yolo.model_file` (the shipped model has 12 classes and is refused; set it once a 14-class model exists, otherwise the OpenCV fallback is offered) and the `max_depth` of the four engine modes that have no depth limit. A pick-and-place chain on a real port is refused while `MovePlanner.placeholders()` is not empty, i.e. while any `grasp.*`, `layout.*` or `layout.reserve_pieces` key is still in `assumed`. The ESP32 firmware builds (`pio run -e esp32dev` succeeded, see section 10.3). The firmware has no hardware watchdog (`esp_task_wdt`); the PC heartbeat (section 10.2) is the only liveness check.
- **Still open in phase 8:** the fault-injection runs on real hardware (unplug USB, cover the camera, ESTOP mid-move, abrupt shutdown then reload, dropped piece, lighting change), running the offset tools and the four-corner mapping on the real board (the tools are done and tested against the simulator and synthetic data, not yet on the robot), trying the undistortion on the real camera, and, if wanted, learning offsets from VERIFY, which needs the vision side to measure where a piece sits inside its square, and the measured recognition and landing rates.
- **Done when:** the system recovers correctly from every case in the failure table; measure the move recognition rate and the rate of the robot landing on the right square.

## 13. Open items

The AI must not invent values for these; ask, then record them in config/settings.yaml once known (and delete the key from `assumed`).

- NEMA 17 model, phase current, inductance (needed to set TB6600 DIP SW4–SW6). Note: the uploaded NEMA17.PDF is a closed-loop motor with an integrated driver, not a plain NEMA 17.
- Mounting of each AS5600 (joint axis or motor axis). With i = 1 (direct drive, confirmed) both give the same angle, so only the physical position needs fixing.
- Rated voltage of the Z DC motor, the drivetrain type (trapezoidal lead screw), screw pitch, and a self-locking mechanism or counterweight that holds Z when power is lost; the actual L298 module (L298N?).
- 5 V supply for the SG90 (needs a 24 to 5 V buck converter or a separate supply).
- Final coordinates of the capture, reserve and park slots: the current values are in section 6.4 and in `layout` of settings.yaml; measure them on the real board, and check that the park position is outside the camera view and the slot pitch fits the piece base diameter.
- Serial baud rate, Z timeout (measure at assembly), maximum acceleration and speed, lost-step threshold (start at 3°).
- Commander and link timeouts: the starting values are in phase 8 ("Before the first run on real hardware") and in `commander` and `link` of settings.yaml. Measure the real reply and done times on the bench, then tighten them; keep `commander.reply_timeout_ms` above `link.reply_timeout_ms` and `commander.done_timeout_ms` above the worst HOME. The loader does not enforce either relation yet.
- Motion time and smoothness: the firmware starts the next MOVE only after both joints have stopped, and the trajectory is cut into segments of `motion.trajectory_step_mm`, so every segment is a full ramp up and down. With `commander.acceleration_deg_s2` 40 and `commander.move_speed_deg_s` 20 a 1 degree segment never reaches the set speed; a model of this (not measured) gives about 32 s for the XY part of one park, source, target, park trip, and about 16 s with 150 deg/s2. Measure the real time, straightness and vibration on the bench, then raise the acceleration (not above `motion.max_accel_deg_s2`) and, if needed, `motion.trajectory_step_mm`; upgrade to a continuous velocity profile only if that is not enough (section 6.3).
- Python dependencies: `requirements.txt` holds the runtime and test packages; the YOLO backend needs `ultralytics` (the shipped weights were trained with 8.4.55), installed only on the machine that runs the detector. Stockfish ships inside the project folder (`stockfish/`, with its licence and source) and `engine.path` points at it with a path relative to the project folder, so the copied folder runs on another Windows PC as it is. A relative `engine.path` with a folder in it is read from the project folder, a bare name is looked up on PATH (`resolve_engine_path` in settings.py); `config/local.yaml` or `STOCKFISH_PATH` can still point one machine at another binary (for example on Linux).
- Notation: in the original architecture document the symbol i means both lead-screw pitch and gear ratio; in this SPEC i is only the gear ratio. Fix the source document for consistency.

## 14. Safety checklist for the first hardware run

1. Run with no load: disconnect the links from the motors, or keep the arm in a safe position, and keep all pieces off the board.
2. Set the TB6600 current low first and raise it gradually to the motor's phase current; check the microstep DIP (16: SW1 OFF, SW2 OFF, SW3 ON).
3. Fuse the 24 V supply; check electrolytic capacitor polarity. The machine has a physical emergency-stop button in the 24 V line; keep the operator next to it, and on the first run press it while a joint turns and while Z runs to make sure it cuts both the TB6600 and the L298 drivers (the ESTOP command and the GUI button need a working PC, USB link and firmware). After the 24 V comes back the firmware does not know it was cut: send `RESET` and `HOME` before any MOVE.
4. Check ENA: ENABLE and DISABLE must act in the right direction (DISABLE leaves the shaft free to turn).
5. Press both Z limit switches by hand; confirm TOP/BOTTOM are detected and `!alarm` fires; test a broken wire.
6. Run Z with a short timeout the first time, with a hand ready to cut power; do not run Z until you are sure it will not drop when power is lost.
7. Run MOVE at low speed and ramp up, comparing the AS5600 angle with the commanded angle.
8. Test the heartbeat: unplug USB while moving, confirm a safe stop with drivers still enabled.
9. Test ESTOP at several positions and speeds before placing real chess pieces.

## 15. Vibe coding tips

- Give one small job at a time and paste only the relevant SPEC sections instead of the whole document.
- Always require the AI to write and run tests before it says done. For firmware, require it to describe how to verify with Serial commands.
- Commit after each phase meets its definition of done; when the AI fixes a bug, paste real Serial logs or real test output instead of describing it in words.
- If the AI proposes changing the protocol, a constant or a safety rule, update the SPEC first and then the code, so the PC and firmware never drift apart.
- Do not let the AI add safety logic only on the PC side; every hardware protection (timeout, limit switch, heartbeat) must live in firmware.
- When moving from the simulator to real hardware, rerun the whole protocol test suite to confirm the simulator and firmware speak the same language.

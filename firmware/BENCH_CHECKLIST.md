# Bench checklist: from the first power-up to a homed arm (stages S1 to S5)

The firmware stages S1 to S5 were verified on a host computer only (unit tests, the Python simulator, the wire-compat replay).
Every value in `config/settings.yaml` that is listed under `assumed:` is a guess until you have measured it on the real
machine. This list is the order in which to do that. For each step it says **what to type**, **the reply you must get**, **what to
look at or measure**, **which `settings.yaml` key to replace**, and **how to stop safely** if it goes wrong.

How to use it:

* Work from top to bottom. Do not go on to the next step until the current one agrees; if it does not, stop and report the lines
  you typed and the lines you got.
* To change a value: edit `config/settings.yaml`, **delete the key from the `assumed:` list at the top of that file once it is
  measured**, run `python -m tools.gen_all` (repository root), then build and flash again (`BRINGUP.md` sections 1 and 2). The
  file is the only place; `pins.h` and `config.h` are generated.
* Do not change the hardware constants of `geometry:` and `drive:` (gear ratio, microstepping, link lengths): if a measurement
  disagrees with them, report it instead.
* Terminal: 115200 baud, line ending LF. Type one line at a time and wait for the reply.
* Motors disconnected from the arm (or the arm supported), TB6600 current low, 24 V fused, your hand on the 24 V switch.

**Safe stop, valid for every step.** `ESTOP` (stops both joints and Z, the drivers stay enabled). `ZSTOP` (Z only). If anything
moves that should not, or a switch does not stop Z, **cut the 24 V switch**, then `RESET` after the power is back. Remember that
`DISABLE` releases the joints: the arm can fall, so support it first.

**Bench setting.** Until `HOME` works (step S5) a `MOVE` is `error:4`. For S1 you may set `motion.bench_move_without_homing: true`
(BENCH ONLY, generated into the firmware), as `BRINGUP.md` section 8 says. Set it back to `false` before S5.

---

## 0. Serial link (before any step)

| Do this | Expected | Look at / measure | Replace |
| --- | --- | --- | --- |
| open the terminal, `INFO` | `INFO FW=4b-s5 PROTO=1`, then `ok` | the reply comes at once, no garbage characters | `serial.baud` (only if you changed the baud rate in both places) |
| `PING` | `ok` | | |
| send 20 `PING` lines quickly | 20 `ok`, none lost | | `serial.queue_depth` (the number of `MOVE`s that fit; see S1) |

Safe stop: nothing can move at this step.

## S1. Joints: direction, steps per revolution, speed and acceleration limits

Motors disconnected from the arm, or the arm supported. Drivers enabled (`ENABLE`). `motion.bench_move_without_homing: true`.

| Do this | Expected | Look at / measure | Replace |
| --- | --- | --- | --- |
| `ENABLE`, then `MOVE A=80 B=0 F=5` | `ok`, `ok` | joint 1 (alpha) turns slowly; **which way?** `POS` counts `NA` up when `A` grows, so the joint must turn in the direction in which the angle of SPEC 4.1 grows (check against the arm's drawing); if it turns the other way, flip the key. | `electrical.tb6600.joint1_dir_high_counts_up` (flip it when it turns the wrong way) |
| `MOVE A=80 B=60 F=5`, then `MOVE A=80 B=0 F=5` | `ok`, `ok` each | joint 2 (beta) turns the increasing way for `B` growing | `electrical.tb6600.joint2_dir_high_counts_up` |
| `MOVE A=90 B=45 F=10`, `WAIT`, `POS` | `ok`, `ok`, `done`, `POS A=90 B=45 ... NA=800 NB=400 ...`, `ok` | **steps per revolution:** with a protractor, joint 1 moved a quarter turn from 0 to 90 degrees (and joint 2 an eighth turn). 800 steps = 90 degrees at 3200 steps per revolution. | none: if the angle you measure is not 90 degrees, check the TB6600 DIP switches (16 microsteps) and **report** the measured angle; `drive.microstepping` is not changed here |
| `MOVE A=77 B=-19.3 F=10`, then `MOVE A=211.8 B=122.4 F=10` | `ok`, `ok` | the shafts go to the soft limits and back; no mechanical stop is hit. Measure the **real** mechanical range of each joint. | `motion.joint_limits.alpha_min_deg`, `motion.joint_limits.alpha_max_deg`, `motion.joint_limits.beta_min_deg`, `motion.joint_limits.beta_max_deg` (put them 2 to 3 degrees inside the mechanical stops) |
| `MOVE A=100 B=45 F=10`, then repeat with `F=15`, `20`, `25`, `30` | `ok` each; the `F` above the ceiling is `error:2` | at each speed listen for a stall or a skipped step (the shaft stops turning, the motor hums). Note the highest `F` that never stalls under the load of the real arm. | `motion.max_speed_deg_s` (about 70 % of the stall speed). `error:2` for `F` above it is the rule, not a fault |
| `ACCEL S=20`, a move, then `ACCEL S=60`, `ACCEL S=100` | `ok`; above the ceiling `error:2` | the same test with the acceleration: raise it until a start or stop stalls, then back off | `motion.max_accel_deg_s2` (about 70 % of the stall value) |
| ten quick reversals `MOVE A=80 B=0 F=20` / `MOVE A=100 B=0 F=20` | `ok` each | after the last one, `POS` shows `NA` equal to the commanded steps and the shaft did not creep (mark it). If it creeps or clicks when it reverses, the DIR signal is too fast for the optocoupler | `motion.direction_change_delay_us` (raise until the reversals are clean) |
| send `MOVE` lines until the reply is `error:3` | `ok` x queue depth, then `error:3` | the number of `ok` is the queue depth the firmware really has | `serial.queue_depth` |
| `MOVE A=90 B=45 F=5`, `WAIT`, then `DISABLE` while it moves | `ok`, `ok`, `ok`, **no `done`** | the shafts stop at once and the TB6600 enable pins go to 0 V | none |

Safe stop: `ESTOP` or `DISABLE` (support the arm first). A joint that turns forever or hits a stop: cut the 24 V switch.

## S2. Z axis: limit switches, travel time, brake, reversal

Z carriage free to move. Limit switches wired normally closed (a broken wire counts as pressed). Keep a hand near the 24 V switch for the first `ZDOWN`.

| Do this | Expected | Look at / measure | Replace |
| --- | --- | --- | --- |
| power up with Z in the middle, `POS` | `Z=MID` | the carriage does not move at boot | |
| press the top switch by hand, wait a moment, `POS` | `Z=TOP` | then press the bottom switch: `Z=BOTTOM`; press both: `!alarm:LIMIT_Z` and an ESTOP (`RESET` to clear) | |
| tap each switch lightly several times (no command) | no false `!alarm:LIMIT_Z` when Z is not at TOP; a release of the **top** switch at TOP without a command is `!alarm:LIMIT_Z` by design | switch bounce does not produce alarms or false `done` | `electrical.limit_switches.debounce_ms` (raise it if a bounce shows up as `Z=MID` flicker) |
| `ZDOWN` with the carriage at TOP | `ok`, then `done` at the bottom switch | **direction:** the carriage goes **down**. If it goes up, swap the two Z motor wires (SPEC 10.2), never the settings. Time it with a stopwatch from the command to the `done` | `electrical.z_axis.full_travel_ms` (the measured time, TOP to BOTTOM) |
| `ZUP` | `ok`, then `done` at the top switch | about the same time | |
| `ZDOWN`, then `ZSTOP` after a second | `ok`, `ok` and no `done` | **brake:** the carriage stops at once and holds (electric brake); it does not creep down under its own weight | |
| `ZDOWN`, wait until it is about 80 % down | | **easing:** the speed drops near the end; the carriage touches the bottom switch without a bang or a bounce | `electrical.z_axis.duty_start_percent`, `electrical.z_axis.duty_peak_percent`, `electrical.z_axis.duty_ramp_ms`, `electrical.z_axis.duty_eased_percent`, `electrical.z_axis.ease_after_travel_percent` (lower the peak if it hits hard; raise the start if it does not get going) |
| `ZDOWN`, wait half the travel, `ZUP` | `ok`, `ok`, a short pause (the brake), then `done` | **reversal rule:** the carriage stops, waits `reverse_settle_ms` (assumed 100 ms, so about 0.1 s), then goes up; no jerk, no L298 heating. A jerk or a hot driver means the motor was still turning | `electrical.z_axis.reverse_settle_ms` (raise it if the carriage still turns when the direction flips; this is the one reversal setting, ZUP, ZDOWN and HOME's Z part all use it) |
| hold the carriage so it cannot reach the bottom, `ZDOWN` | `!alarm:Z_TIMEOUT` after 1.5 x the travel time | Z braked; `RESET`, then home again later | |
| two L298 PWM channels at once: `ZDOWN` and a `GRIP S=90` | both work, the servo does not twitch | the Z LEDC channel and the servo LEDC channel do not disturb each other | `electrical.z_axis.ledc_channel`, `electrical.z_axis.pwm_resolution_bits` (hardware assignments: change only if a conflict shows up) |

Safe stop: `ZSTOP`, or `ESTOP`; if a switch does not stop the carriage, cut the 24 V switch. `DISABLE` never stops Z.

## S3. Gripper servo: angles and pulse widths

Gripper detached from anything it could crush, or the servo free. The servo is not touched at power-up (no twitch).

| Do this | Expected | Look at / measure | Replace |
| --- | --- | --- | --- |
| power up, look at the servo | no movement, no buzzing | the first `GRIP` is the first pulse | |
| `GRIP S=90` | `ok` | the horn goes to the middle; measure the angle | |
| `GRIP S=0`, `GRIP S=180` | `ok` each | the horn reaches both ends of its travel without stalling (no buzzing at the end). If the angle is off by a few degrees, the pulse widths are not the servo's | `electrical.servo.pulse_at_0_deg_us`, `electrical.servo.pulse_at_180_deg_us` (from the servo's datasheet or by trial) |
| `GRIP S=181` | `error:2` | | |
| close the real gripper on a piece, `GRIP S=30`, `GRIP S=60`, `GRIP S=90` | `ok` | the jaws open and close; note the angle at which they just touch the piece and the angle at which they are fully open, without forcing the mechanism | `electrical.servo.angle_min_deg`, `electrical.servo.angle_max_deg` (the physical limits of the gripper, so no `GRIP` can force it) |
| `ESTOP`, `DISABLE`, then `GRIP S=45` | the servo stays where it was; `GRIP` is `error:5` in the ESTOP | `GRIP` needs neither drivers nor homing | |
| servo channel | no jitter while Z moves | | `electrical.servo.ledc_channel`, `electrical.servo.pwm_resolution_bits` (hardware assignments: change only if a conflict shows up) |

The PC side keeps its own gripper angles (`grasp.open_deg` and `grasp.close_deg.*`): see the last section, after S5.

Safe stop: `ESTOP` does not move the servo; to release the piece send `GRIP S=<open angle>`; if the servo buzzes against a stop, cut the 24 V switch.

## S4. Sensors: ADS1115, the two AS5600, k and b, step loss

Joints still, arm supported. Check the wiring of `BRINGUP.md` section 11 first.

| Do this | Expected | Look at / measure | Replace |
| --- | --- | --- | --- |
| reset, wait a second, `POS` | `SA` and `SB` not 0 and steady | scatter of about 1 degree while still | `electrical.as5600.average_samples` (more samples = steadier but slower) |
| measure the supply of the AS5600 with a multimeter and compare with `A2` | about 3.3 V | the Vdd reading is the reference of every ratio | `electrical.as5600.vdd_min_v` (a little below the real supply, so a sagging supply alarms) |
| put joint 1 at two known angles (protractor or stops), `POS` at each | `SA` changes by the angle you turned | write down `SA` at both angles with `k = 1`, `b = 0`, then solve `k` and `b`: `k = (angle2 - angle1) / (SA2 - SA1)`, `b = angle1 - k * SA1`. A negative `k` means the sensor counts the other way. | `electrical.as5600.joint1_alpha_k`, `electrical.as5600.joint1_alpha_b_deg` |
| the same for joint 2 | the same | the same | `electrical.as5600.joint2_beta_k`, `electrical.as5600.joint2_beta_b_deg` |
| after the new `k` and `b`, `POS` at the two angles | `SA` and `SB` equal the angles within about 1 degree | | |
| the sensor sampling | a new reading about every quarter of a second | no I2C errors | `electrical.ads1115.data_rate_sps`, `electrical.ads1115.i2c_clock_hz`, `electrical.ads1115.i2c_timeout_ms` (leave them unless a reading is noisy or the bus is slow) |
| disconnect SDA | `!alarm:SENSOR_FAULT` once, after about half a second | a controlled stop: no ESTOP flag, the drivers keep holding; `RESET` after reconnecting | `electrical.ads1115.no_answer_fault_ms` (raise it if a noisy bus raises false faults) |
| **step-loss behaviour.** `MOVE A=120 B=45 F=5`, hold joint 1 with your hand for a moment while it moves, let go, `WAIT`, `POS` | the move finishes with `done`; `NA` says it arrived, but `SA` is lower than `A` by the angle you held back | the firmware measures, the PC compares: after a normal move `SA - A` is below 1 degree, after the held one it is clearly larger | `motion.step_loss_threshold_deg` (above the largest normal difference, below the smallest lost-step difference) |

Safe stop: the sensors cannot move anything. `ESTOP` if something moves; `RESET` after a `SENSOR_FAULT`.

## S5. Homing, heartbeat, ESTOP

`motion.bench_move_without_homing: false`. Sensors reading (S4 done), Z free, joints supported.

| Do this | Expected | Look at / measure | Replace |
| --- | --- | --- | --- |
| `MOVE A=90 B=45 F=20` | `error:4` | not homed | |
| `ZDOWN`, wait for `done`, `HOME` | `ok`, then `done` about a quarter of a second after Z is at the top | Z rises **slower** than a `ZUP`; the joints do not move at all | `electrical.z_axis.home_duty_percent` (slow enough to stop cleanly on the switch, fast enough not to stall) |
| `POS` | `NA`, `NB` equal the steps of `SA`, `SB` (`angle x 3200 / 360`); `Z=TOP` | the step counters were set from the sensors | |
| `MOVE A=90 B=45 F=20` | `ok` | accepted now | |
| `ZDOWN`, half the travel, `HOME Z` | `ok`, a short pause, Z rises, `done` | the reversal rule; the arm is not homed after `HOME Z` alone | |
| block Z, `HOME` | `!alarm:Z_TIMEOUT` after 3 x the travel time | Z braked; `RESET` | `electrical.z_axis.home_timeout_factor` |
| `HOME`, then `ZSTOP` while Z rises | `ok`, `ok`, no `done` | not homed | |
| `HOME`, `DISABLE` at the top, `ENABLE`, `MOVE ...` | no `done`; `error:4` | homing is mandatory after `DISABLE` | |
| **heartbeat.** `PING`, then send nothing for 2 s, while a slow `MOVE A=120 B=45 F=5` runs | `!alarm:HB_TIMEOUT` once after the timeout | the joints **decelerate** and stop, Z braked, the drivers **keep holding**; no ESTOP flag | `timeouts.heartbeat_timeout_ms` (long enough for the PC's `PING` interval plus a slow cycle, short enough to stop a runaway) |
| `MOVE ...` after it | `error:4` | homing is mandatory again | |
| the PC's `PING` rhythm | no `HB_TIMEOUT` over ten minutes of `PING` every interval | | `commander.ping_interval_ms` (well below the heartbeat timeout) |
| **ESTOP.** `MOVE A=120 B=45 F=5`, `ESTOP` | `!alarm:ESTOP` | the joints stop at once, Z brakes, the drivers keep holding; everything but `POS`, `INFO`, `PING`, `ZSTOP`, `ESTOP`, `RESET`, `DISABLE` is `error:5`; `RESET`, `ENABLE`, `HOME` | |
| unplug USB while the arm moves slowly | `HB_TIMEOUT` stop (the PC cannot see it) | the arm slows and stops, the motors keep holding | |

Safe stop: `ESTOP`; to end a heartbeat test, simply stop sending `PING`. If the joints do not slow down, cut the 24 V switch.

---

## After S5: the values the PC side and the board layout need

These are not firmware stages. They are `assumed:` too and must be confirmed on the real arm before phase 4 closes. They are measured with the arm homed.

| What | How | Replace |
| --- | --- | --- |
| speed and acceleration the PC asks for | below the firmware ceilings; run a long `MOVE` sequence without a lost step | `commander.move_speed_deg_s`, `commander.acceleration_deg_s2` |
| time the gripper needs to close | watch the jaws close on a piece | `commander.grip_settle_ms` |
| how far from the target a start position may be | the largest `SA - A` seen after a normal move plus a margin | `commander.start_tolerance_deg` |
| the timeouts of the PC commander | the longest normal reply, `done` and queue wait seen on the bench, plus a margin | `commander.reply_timeout_ms`, `commander.done_timeout_ms` (above the HOME Z timeout of 3 x `full_travel_ms`), `commander.send_timeout_ms`, `commander.queue_retry_ms`, `commander.queue_full_timeout_ms`, `link.write_timeout_ms` |
| gripper angles per piece | grip each piece with `GRIP S=<angle>` and find the angle that holds it without crushing | `grasp.open_deg`, `grasp.close_deg.P`, `grasp.close_deg.N`, `grasp.close_deg.B`, `grasp.close_deg.R`, `grasp.close_deg.Q`, `grasp.close_deg.K` |
| capture, reserve and park positions | move the arm to each slot with `MOVE` and read the position | `layout.capture_slots.x_mm`, `layout.capture_slots.y_mm`, `layout.reserve_slots.x_mm`, `layout.reserve_slots.y_mm`, `layout.park.x_mm`, `layout.park.y_mm`, `layout.reserve_pieces` |

Safe stop: the same as above; `ESTOP` first.

What to report after a session: for every step the lines you typed and the lines you got, the measured values (travel time, angles at
the two known positions for `k` and `b`, stall speeds, the time of the heartbeat stop), and anything that did not agree.

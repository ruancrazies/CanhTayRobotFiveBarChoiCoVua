"""Z reversal (stage 4b-1b, SPEC 5.1 and 10.2): the setting and the Python simulator.

A ZUP or ZDOWN that arrives while Z moves the other way first brakes Z and waits ``electrical.z_axis.reverse_settle_ms`` before
the motor is driven the other way. A command in the direction Z already moves does not restart the motor: no new ramp and no
new timeout. The C++ core is held to the same rules by firmware/test/test_zaxis, test_zcommands and the wire-compat scripts
(tests/test_wire_compat.py).

The bench has a manual clock and a Z travel of 1 s (TOP at position 0, BOTTOM at 1), a Z timeout of 1.5 s, and the settle time
of settings.yaml (0.1 s).
"""

from __future__ import annotations

import pytest

from desktop_app.hardware.esp32_simulator import SimConfig
from desktop_app.utils.settings import load_settings
from tests.sim_support import Bench

SETTINGS = load_settings(overlay=False)
Z = SETTINGS.electrical.z_axis
SETTLE_S = Z.reverse_settle_ms / 1000.0


def test_the_settling_time_is_a_setting_and_still_assumed() -> None:
    assert Z.reverse_settle_ms == 100
    assert "electrical.z_axis.reverse_settle_ms" in SETTINGS.assumed


def test_the_simulator_takes_the_settling_time_from_settings() -> None:
    config = SimConfig.from_settings(SETTINGS, z_travel_s=1.0, home_joints_s=0.5, initial_joint_deg=(0.0, 0.0))
    assert config.z_reverse_settle_s == pytest.approx(0.1)


def test_a_negative_settling_time_is_refused() -> None:
    with pytest.raises(ValueError):
        Bench(z_reverse_settle_s=-0.001)


# --------------------------------------------------------------------------- #
# Against the running move: brake, settle, then drive
# --------------------------------------------------------------------------- #


def test_a_reversal_waits_the_settling_time_before_z_moves_again() -> None:
    bench = Bench()
    assert bench.send("ZDOWN") == ["ok"]
    assert bench.advance(0.3) == []  # Z is at 0.3 of the way down
    assert bench.send("ZUP") == ["ok"]  # braked here; 0.3 of the way back is 0.3 s of travel
    # Without the settling time Z would be back at TOP at 0.6 s; with it the motor only starts at 0.4 s and is there at 0.7 s.
    assert bench.advance(0.35) == [] and bench.pos()["Z"] == "MID"  # t = 0.65
    assert bench.advance(0.04) == []  # t = 0.69
    assert bench.advance(0.02) == ["done"]  # t = 0.71
    assert bench.pos()["Z"] == "TOP"


def test_z_stands_still_while_it_settles() -> None:
    bench = Bench()
    bench.send("ZDOWN")
    bench.advance(0.3)
    bench.send("ZUP")
    bench.advance(0.09)  # inside the settling time: the motor has not been started
    bench.send("ZSTOP")  # braked where it was, no done
    assert bench.advance(5.0) == []
    bench.send("ZUP")  # 0.3 of the way is left, and now there is no motor to wait for (it was stopped, not reversed)
    assert bench.advance(0.29) == [] and bench.advance(0.02) == ["done"]


def test_a_reversal_ends_with_one_done_only_and_the_replaced_move_never_sends_its_done() -> None:
    bench = Bench()
    bench.send("ZDOWN")
    bench.advance(0.3)
    bench.send("ZUP")
    assert bench.advance(2.0) == ["done"]


def test_the_timeout_of_the_reversed_move_starts_when_the_motor_does() -> None:
    bench = Bench()
    bench.send("ZDOWN")
    bench.advance(0.3)
    bench.sim.inject_z_stall()  # Z sticks half way: no switch is ever reached, the timeout is what ends the move
    bench.advance(1.0)
    assert bench.send("ZUP") == ["ok"]  # against the stuck move: brake, settle, then the new move with its own timeout
    timeout = bench.config.z_timeout_s  # 1.5 s from the start of the motor, which is 0.1 s later than the command
    assert bench.advance(timeout - 0.05) == []  # 1.45 s after the command: still inside
    assert bench.advance(0.1) == []  # 1.55 s: the old behaviour (timeout from the command) has fired by now
    assert bench.advance(0.1) == ["!alarm:Z_TIMEOUT"]  # 1.65 s


def test_a_reversal_with_no_settling_time_reverses_at_once() -> None:
    bench = Bench(z_reverse_settle_s=0.0)
    bench.send("ZDOWN")
    bench.advance(0.3)
    assert bench.send("ZUP") == ["ok"]
    assert bench.advance(0.29) == [] and bench.advance(0.02) == ["done"]


def test_a_reversal_that_ends_where_z_already_is_just_brakes() -> None:
    """ZDOWN and, in the same instant, ZUP: Z has not left TOP, so there is nothing to drive and nothing to settle."""
    bench = Bench()
    bench.send("ZDOWN")
    assert bench.send("ZUP") == ["ok", "done"]
    assert bench.pos()["Z"] == "TOP"


# --------------------------------------------------------------------------- #
# In the direction Z already moves: nothing restarts
# --------------------------------------------------------------------------- #


def test_the_same_direction_does_not_restart_the_timeout() -> None:
    bench = Bench()
    bench.sim.inject_z_stall()
    bench.send("ZDOWN")
    bench.advance(1.0)
    assert bench.send("ZDOWN") == ["ok"]  # the move that is running carries on
    assert bench.advance(0.45) == []  # 1.45 s after the first command
    assert bench.advance(0.1) == ["!alarm:Z_TIMEOUT"]  # 1.55 s: 1.5 s after the FIRST command, not after the second


def test_the_same_direction_is_ok_and_the_move_ends_with_a_single_done() -> None:
    bench = Bench()
    bench.send("ZDOWN")
    bench.advance(0.5)
    assert bench.send("ZDOWN") == ["ok"]
    assert bench.advance(0.49) == []
    assert bench.advance(0.02) == ["done"]
    assert bench.advance(5.0) == []


def test_a_same_direction_command_during_the_settling_time_does_not_extend_it() -> None:
    bench = Bench()
    bench.send("ZDOWN")
    bench.advance(0.3)
    bench.send("ZUP")  # the motor starts at 0.4 s and is at TOP 0.3 s later, 0.7 s
    bench.advance(0.05)
    assert bench.send("ZUP") == ["ok"]  # t = 0.35
    assert bench.advance(0.34) == []  # t = 0.69
    assert bench.advance(0.02) == ["done"]  # t = 0.71


def test_a_reversal_during_a_homing_z_phase_is_a_reversal_too() -> None:
    bench = Bench(initial_z="BOTTOM")
    assert bench.send("HOME Z") == ["ok"]
    bench.advance(0.3)  # Z is 0.3 of the way up
    assert bench.send("ZDOWN") == ["ok"]
    assert bench.advance(0.35) == []  # braked and settling, then 0.7 of the travel
    assert bench.advance(0.5) == ["done"]
    assert bench.pos()["Z"] == "BOTTOM"

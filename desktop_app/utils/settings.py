"""Typed loader for config/settings.yaml: the single source of every changeable value (SPEC rule 7).

``config/settings.yaml`` is turned into frozen, typed dataclasses. The loader refuses to start on anything
malformed: a missing key, an unknown key, a wrong type, or a physically impossible combination.

An optional, git-ignored ``config/local.yaml`` overlays per-machine values (the Stockfish path, the serial port). It
uses the same keys as settings.yaml and only overrides: it may not add a key, and it may not touch ``assumed``.
Precedence for the engine path, highest first: the ``STOCKFISH_PATH`` environment variable (blank counts as unset),
then ``engine.path`` of config/local.yaml, then ``engine.path`` of config/settings.yaml (:class:`PathSource`).

``Settings.assumed`` lists the dotted key paths that are not confirmed on the real hardware. The planner and the Robot
Commander read it to decide what is still a placeholder.

The firmware headers (firmware/include/pins.h, config.h) and docs/CONFIG_REFERENCE.md are generated from this file by
``python -m tools.gen_all``.
"""

from __future__ import annotations

import dataclasses
import logging
import math
import os
from collections.abc import Mapping as MappingABC
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from types import MappingProxyType
from typing import Any, Mapping, Optional, Union, get_args, get_origin, get_type_hints

import yaml

logger = logging.getLogger(__name__)

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_SETTINGS_PATH = REPO_ROOT / "config" / "settings.yaml"
DEFAULT_LOCAL_PATH = REPO_ROOT / "config" / "local.yaml"  # optional, never tracked by git
STOCKFISH_PATH_ENV = "STOCKFISH_PATH"


def resolve_engine_path(path: str) -> str:
    """The file the engine is started from, for an ``engine.path`` value from any of its three sources.

    * a bare name (``stockfish``) stays as it is: the operating system looks it up on PATH;
    * an absolute or rooted path stays as it is;
    * a relative path with a folder in it (``stockfish/stockfish.exe``) is read from the repository root, not from the folder the
      program was started in, so an engine shipped inside the project folder is found wherever that folder is copied to.
    """
    candidate = Path(path)
    if candidate.anchor or len(candidate.parts) <= 1:
        return path
    return str(REPO_ROOT / candidate)

# Facts about the ESP32 and the ADS1115 (chip limits, not settings).
_ESP32_INPUT_ONLY_GPIOS = frozenset(range(34, 40))
_ESP32_MAX_GPIO = 39
_ESP32_LEDC_CHANNELS = 16
_ESP32_LEDC_MAX_RESOLUTION_BITS = 20
_ADS1115_ADDRESSES = frozenset({0x48, 0x49, 0x4A, 0x4B})
_ADS1115_CHANNELS = frozenset({0, 1, 2, 3})
_ADS1115_PGA_FULL_SCALES_V = frozenset({6.144, 4.096, 2.048, 1.024, 0.512, 0.256})  # the six PGA settings of the chip
_ADS1115_DATA_RATES_SPS = frozenset({8, 16, 32, 64, 128, 250, 475, 860})  # the eight data rates of the chip
_LEVELS = frozenset({"HIGH", "LOW"})
_PERCENT_MAX = 100
_UINT8_MAX = 255  # the firmware stores these in uint8_t / uint16_t / uint32_t constants
_UINT16_MAX = 65535
_UINT32_MAX = 4294967295
_Z_MAX_STEPS_S = 8000  # MAX_SPS of firmware/src/main.cpp: the fastest any stepper (Z included) is pulsed
_MAX_SINGULARITY_MARGIN_DEG = 90.0  # the margin mu lives in [0, 90)
_RESERVE_PIECE_SYMBOLS = frozenset({"Q", "R", "B", "N"})  # the only pieces a pawn can promote to
_US_PER_S = 1000000.0  # unit conversion: microseconds in a second (the PWM period of the servo)
_SERVO_SPAN_DEG = 180.0  # the servo pulses map 0 to 180 degrees (the keys pulse_at_0_deg_us / pulse_at_180_deg_us)
_DEGREES_PER_TURN = 360.0  # one turn of an AS5600: the span of theta = k * r * 360 + b
_MS_PER_S = 1000.0  # unit conversion: settings.yaml holds milliseconds, the PC code works in seconds
_ENGINE_MODE_KEYS = ("beginner", "amateur", "player", "master", "grandmaster")
_UCI_OPTIONS_PATHS = ("engine.default_options",)  # plus every ``engine.modes.<mode>.options``


class ConfigError(ValueError):
    """Raised when settings.yaml (or the local overlay) is missing, malformed or inconsistent."""


class PathSource(str, Enum):
    """Where ``Settings.engine.path`` came from (highest precedence first)."""

    ENVIRONMENT = "environment"  # the STOCKFISH_PATH variable
    LOCAL_FILE = "local_file"  # engine.path in config/local.yaml
    SETTINGS_FILE = "settings_file"  # engine.path in config/settings.yaml


def to_seconds(milliseconds: float) -> float:
    """A duration of settings.yaml (milliseconds) in seconds."""
    return milliseconds / _MS_PER_S


def _positive(section: str, **values: Any) -> None:
    for name, value in values.items():
        if not value > 0:
            raise ConfigError(f"{section}.{name} must be > 0, got {value}")


def _optional_positive(section: str, **values: Any) -> None:
    for name, value in values.items():
        if value is not None and not value > 0:
            raise ConfigError(f"{section}.{name} must be > 0 or null, got {value}")


def _within_unit(section: str, name: str, value: float) -> None:
    """A ratio of settings.yaml: 0 to 1."""
    if not 0 <= value <= 1:
        raise ConfigError(f"{section}.{name} must be within 0..1, got {value}")


def _within(section: str, name: str, value: Any, low: int, high: int) -> None:
    if not low <= value <= high:
        raise ConfigError(f"{section}.{name} must be within {low}..{high}, got {value}")


# --------------------------------------------------------------------------- #
# Geometry and drive
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class GeometryConfig:
    """Mechanical dimensions in millimetres (SPEC 4.1)."""

    motor_axis_distance_mm: float  # l
    driving_link_mm: float  # m
    driven_link_mm: float  # n
    motor_to_board_edge_mm: float  # k
    square_size_mm: float  # s
    board_border_mm: float
    squares_per_side: int
    z_travel_mm: float  # h

    def __post_init__(self) -> None:
        _positive(
            "geometry",
            motor_axis_distance_mm=self.motor_axis_distance_mm,
            driving_link_mm=self.driving_link_mm,
            driven_link_mm=self.driven_link_mm,
            motor_to_board_edge_mm=self.motor_to_board_edge_mm,
            square_size_mm=self.square_size_mm,
            squares_per_side=self.squares_per_side,
            z_travel_mm=self.z_travel_mm,
        )
        if self.board_border_mm < 0:
            raise ConfigError(f"geometry.board_border_mm must be >= 0, got {self.board_border_mm}")

    @property
    def motor1_xy_mm(self) -> tuple[float, float]:
        """Motor #1 axis (angle alpha) at (-l/2, 0)."""
        return (-self.motor_axis_distance_mm / 2.0, 0.0)

    @property
    def motor2_xy_mm(self) -> tuple[float, float]:
        """Motor #2 axis (angle beta) at (+l/2, 0)."""
        return (self.motor_axis_distance_mm / 2.0, 0.0)

    @property
    def board_size_mm(self) -> float:
        """Side of the square board including its border (300 mm)."""
        return self.squares_per_side * self.square_size_mm + 2.0 * self.board_border_mm

    @property
    def board_center_xy_mm(self) -> tuple[float, float]:
        """Board centre on the Y axis, (0, 300) for the reference build."""
        return (0.0, self.motor_to_board_edge_mm + self.board_size_mm / 2.0)

    @property
    def first_square_center_xy_mm(self) -> tuple[float, float]:
        """Centre of square A1 (file A, rank 1): (-108.5, 191.5) for the reference build."""
        x = -self.board_size_mm / 2.0 + self.board_border_mm + self.square_size_mm / 2.0
        y = self.motor_to_board_edge_mm + self.board_border_mm + self.square_size_mm / 2.0
        return (x, y)


@dataclass(frozen=True)
class DriveConfig:
    """Stepper drive chain (SPEC 4.1: pulses/rev = 200 * f * i)."""

    full_steps_per_rev: int
    microstepping: int  # f
    gear_ratio: float  # i

    def __post_init__(self) -> None:
        _positive(
            "drive",
            full_steps_per_rev=self.full_steps_per_rev,
            microstepping=self.microstepping,
            gear_ratio=self.gear_ratio,
        )

    @property
    def pulses_per_rev(self) -> float:
        """Pulses per revolution of the driving link: 3200 when i = 1."""
        return self.full_steps_per_rev * self.microstepping * self.gear_ratio

    @property
    def joint_resolution_deg(self) -> float:
        """Joint angle resolution: 0.1125 degrees when i = 1."""
        return 360.0 / self.pulses_per_rev


# --------------------------------------------------------------------------- #
# Pins
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class JointPins:
    ena: int
    dir: int
    pul: int


@dataclass(frozen=True)
class ZMotorPins:
    """A4988 driving the Z stepper (Nema17)."""

    en: int
    step: int
    dir: int


@dataclass(frozen=True)
class I2cPins:
    sda: int
    scl: int


@dataclass(frozen=True)
class PinsConfig:
    """ESP32 GPIO assignment (SPEC 4.2)."""

    joint1: JointPins
    joint2: JointPins
    z_motor: ZMotorPins
    i2c: I2cPins  # AS5600 #1 (alpha)
    i2c2: I2cPins  # AS5600 #2 (beta)
    servo_pwm: int
    limit_top: int
    limit_bottom: int

    def all_pins(self) -> dict[str, int]:
        """Every assigned GPIO keyed by a dotted role name."""
        return {
            "joint1.ena": self.joint1.ena,
            "joint1.dir": self.joint1.dir,
            "joint1.pul": self.joint1.pul,
            "joint2.ena": self.joint2.ena,
            "joint2.dir": self.joint2.dir,
            "joint2.pul": self.joint2.pul,
            "z_motor.en": self.z_motor.en,
            "z_motor.step": self.z_motor.step,
            "z_motor.dir": self.z_motor.dir,
            "i2c.sda": self.i2c.sda,
            "i2c.scl": self.i2c.scl,
            "i2c2.sda": self.i2c2.sda,
            "i2c2.scl": self.i2c2.scl,
            "servo_pwm": self.servo_pwm,
            "limit_top": self.limit_top,
            "limit_bottom": self.limit_bottom,
        }

    def __post_init__(self) -> None:
        pins = self.all_pins()
        for role, gpio in pins.items():
            if not 0 <= gpio <= _ESP32_MAX_GPIO:
                raise ConfigError(f"pins.{role}: GPIO {gpio} is outside 0..{_ESP32_MAX_GPIO}")
        by_gpio: dict[int, str] = {}
        for role, gpio in pins.items():
            if gpio in by_gpio:
                raise ConfigError(f"pins: GPIO {gpio} is assigned twice ({by_gpio[gpio]} and {role})")
            by_gpio[gpio] = role
        inputs = {"limit_top", "limit_bottom"}
        for role, gpio in pins.items():
            if role not in inputs and gpio in _ESP32_INPUT_ONLY_GPIOS:
                raise ConfigError(f"pins.{role}: GPIO {gpio} is input-only on the ESP32")


# --------------------------------------------------------------------------- #
# Electrical conventions (SPEC 4.3)
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class Tb6600DipConfig:
    sw1_on: bool
    sw2_on: bool
    sw3_on: bool


@dataclass(frozen=True)
class Tb6600Config:
    wiring: str
    microstep_dip: Tb6600DipConfig
    ena_level_driver_enabled: str
    ena_level_driver_disabled: str
    low_active_enables_stepper: bool
    auto_enable: bool
    joint1_dir_high_counts_up: bool
    joint2_dir_high_counts_up: bool

    def __post_init__(self) -> None:
        if self.wiring != "common_anode":
            raise ConfigError(
                f"electrical.tb6600.wiring must be 'common_anode' (ENA polarity depends on it), got {self.wiring!r}"
            )
        for name in ("ena_level_driver_enabled", "ena_level_driver_disabled"):
            value = getattr(self, name)
            if value not in _LEVELS:
                raise ConfigError(f"electrical.tb6600.{name} must be HIGH or LOW, got {value!r}")
        if self.ena_level_driver_enabled == self.ena_level_driver_disabled:
            raise ConfigError("electrical.tb6600: enabled and disabled ENA levels must differ")


@dataclass(frozen=True)
class LimitSwitchConfig:
    contact: str
    com_connected_to: str
    external_pulldown_ohm: int
    idle_level: str
    actuated_level: str
    debounce_min_ms: int
    debounce_max_ms: int
    debounce_ms: int

    def __post_init__(self) -> None:
        if self.contact != "NC":
            raise ConfigError(
                f"electrical.limit_switches.contact must be 'NC' (fail-safe on a broken wire), got {self.contact!r}"
            )
        if self.idle_level != "HIGH" or self.actuated_level != "LOW":
            raise ConfigError(
                "electrical.limit_switches: NC switches must read HIGH when idle and LOW when actuated or broken"
            )
        _positive(
            "electrical.limit_switches",
            external_pulldown_ohm=self.external_pulldown_ohm,
            debounce_min_ms=self.debounce_min_ms,
            debounce_max_ms=self.debounce_max_ms,
        )
        if self.debounce_min_ms > self.debounce_max_ms:
            raise ConfigError("electrical.limit_switches: debounce_min_ms must be <= debounce_max_ms")
        if not self.debounce_min_ms <= self.debounce_ms <= self.debounce_max_ms:
            raise ConfigError(
                f"electrical.limit_switches.debounce_ms {self.debounce_ms} must be within "
                f"debounce_min_ms..debounce_max_ms ({self.debounce_min_ms}..{self.debounce_max_ms})"
            )
        _within("electrical.limit_switches", "debounce_ms", self.debounce_ms, 1, _UINT8_MAX)


@dataclass(frozen=True)
class Ads1115Config:
    address: int
    addr_pin_tied_to: str
    pga_full_scale_v: float
    enabled: bool
    data_rate_sps: int
    i2c_clock_hz: int
    i2c_timeout_ms: int
    no_answer_fault_ms: int

    def __post_init__(self) -> None:
        if self.address not in _ADS1115_ADDRESSES:
            raise ConfigError(f"electrical.ads1115.address {self.address:#x} is not a valid ADS1115 address")
        if self.pga_full_scale_v not in _ADS1115_PGA_FULL_SCALES_V:
            raise ConfigError(
                f"electrical.ads1115.pga_full_scale_v must be one of {sorted(_ADS1115_PGA_FULL_SCALES_V)}, got {self.pga_full_scale_v!r}"
            )
        if self.data_rate_sps not in _ADS1115_DATA_RATES_SPS:
            raise ConfigError(
                f"electrical.ads1115.data_rate_sps must be one of {sorted(_ADS1115_DATA_RATES_SPS)}, got {self.data_rate_sps!r}"
            )
        _positive("electrical.ads1115", i2c_clock_hz=self.i2c_clock_hz, i2c_timeout_ms=self.i2c_timeout_ms)
        _within("electrical.ads1115", "i2c_clock_hz", self.i2c_clock_hz, 1, _UINT32_MAX)
        _within("electrical.ads1115", "i2c_timeout_ms", self.i2c_timeout_ms, 1, _UINT16_MAX)
        _within("electrical.ads1115", "no_answer_fault_ms", self.no_answer_fault_ms, 1, _UINT32_MAX)
        if not self.i2c_timeout_ms < self.no_answer_fault_ms:
            raise ConfigError("electrical.ads1115: i2c_timeout_ms must be shorter than no_answer_fault_ms")


@dataclass(frozen=True)
class As5600Config:
    output_mode: str
    outs_register: int
    output_min_percent_vdd: float
    output_max_percent_vdd: float
    joint1_alpha_adc_channel: int
    joint2_beta_adc_channel: int
    vdd_adc_channel: int
    r_fault_low: float
    r_fault_high: float
    vdd_min_v: float
    system_error_deg: float
    joint1_alpha_k: float
    joint1_alpha_b_deg: float
    joint2_beta_k: float
    joint2_beta_b_deg: float
    average_samples: int

    def __post_init__(self) -> None:
        if self.output_mode != "analog":
            raise ConfigError(f"electrical.as5600.output_mode must be 'analog', got {self.output_mode!r}")
        if not self.output_min_percent_vdd < self.output_max_percent_vdd:
            raise ConfigError("electrical.as5600: output_min_percent_vdd must be < output_max_percent_vdd")
        channels = (self.joint1_alpha_adc_channel, self.joint2_beta_adc_channel, self.vdd_adc_channel)
        if any(ch not in _ADS1115_CHANNELS for ch in channels):
            raise ConfigError(f"electrical.as5600: ADC channels must be within 0..3, got {channels}")
        if len(set(channels)) != len(channels):
            raise ConfigError(f"electrical.as5600: ADC channels must be distinct, got {channels}")
        if not 0.0 <= self.r_fault_low < self.r_fault_high <= 1.0:
            raise ConfigError("electrical.as5600: need 0 <= r_fault_low < r_fault_high <= 1")
        _positive("electrical.as5600", system_error_deg=self.system_error_deg, vdd_min_v=self.vdd_min_v)
        for name in ("joint1_alpha_k", "joint1_alpha_b_deg", "joint2_beta_k", "joint2_beta_b_deg"):
            value = getattr(self, name)
            if not math.isfinite(value):
                raise ConfigError(f"electrical.as5600.{name} must be a finite number, got {value!r}")
        for name in ("joint1_alpha_k", "joint2_beta_k"):
            if getattr(self, name) == 0:
                raise ConfigError(f"electrical.as5600.{name} must not be 0 (the angle would never change)")
        _within("electrical.as5600", "average_samples", self.average_samples, 1, _UINT8_MAX)


@dataclass(frozen=True)
class ZAxisConfig:
    """The Z axis: a Nema17 stepper on an A4988 (MS1..MS3 at 3V3 = 1/16 step), driven by the firmware as stepper 3 (``ST 3``).

    The PC chooses speeds and acceleration and waits for the TOP / BOTTOM switch; the firmware only makes the pulses and stops Z
    by itself on the switch it runs into."""

    driver: str
    full_steps_per_rev: int
    microstepping: int
    raise_dir_high: bool
    speed_steps_s: int
    eased_speed_steps_s: int
    home_speed_steps_s: int
    accel_steps_s2: int
    timeout_factor: float
    full_travel_ms: Optional[int]
    ease_after_travel_percent: int
    reverse_settle_ms: int
    home_timeout_factor: float

    def __post_init__(self) -> None:
        if self.driver != "A4988":
            raise ConfigError(f"electrical.z_axis.driver must be 'A4988' (the Z motor is a stepper), got {self.driver!r}")
        _positive("electrical.z_axis", full_steps_per_rev=self.full_steps_per_rev, microstepping=self.microstepping)
        if self.microstepping not in (1, 2, 4, 8, 16):
            raise ConfigError(f"electrical.z_axis.microstepping must be 1, 2, 4, 8 or 16 (A4988), got {self.microstepping}")
        for name in ("speed_steps_s", "eased_speed_steps_s", "home_speed_steps_s"):
            _within("electrical.z_axis", name, getattr(self, name), 1, _Z_MAX_STEPS_S)
        if self.eased_speed_steps_s > self.speed_steps_s:
            raise ConfigError("electrical.z_axis: eased_speed_steps_s must not exceed speed_steps_s (easing slows Z down)")
        _within("electrical.z_axis", "accel_steps_s2", self.accel_steps_s2, 100, _UINT32_MAX)
        _within("electrical.z_axis", "ease_after_travel_percent", self.ease_after_travel_percent, 1, _PERCENT_MAX)
        _within("electrical.z_axis", "reverse_settle_ms", self.reverse_settle_ms, 0, _UINT16_MAX)
        if self.home_timeout_factor < 1.0:
            raise ConfigError(f"electrical.z_axis.home_timeout_factor must be >= 1, got {self.home_timeout_factor}")
        _optional_positive("electrical.z_axis", full_travel_ms=self.full_travel_ms)
        if self.full_travel_ms is not None:
            _within("electrical.z_axis", "full_travel_ms", self.full_travel_ms, 1, _UINT32_MAX)
        if self.timeout_factor < 1.0:
            raise ConfigError(
                f"electrical.z_axis.timeout_factor must be >= 1 (the full travel must fit), got {self.timeout_factor}"
            )

    @property
    def steps_per_rev(self) -> int:
        """Z steps per motor turn (200 x 16 = 3200)."""
        return self.full_steps_per_rev * self.microstepping


@dataclass(frozen=True)
class ServoConfig:
    model: str
    pwm_frequency_hz: int
    pulse_at_0_deg_us: int
    pulse_at_180_deg_us: int
    angle_min_deg: float
    angle_max_deg: float
    pwm_resolution_bits: int
    ledc_channel: int
    separate_5v_supply: bool
    common_gnd_with_esp32: bool
    separate_ledc_channel_and_timer: bool

    def __post_init__(self) -> None:
        _positive("electrical.servo", pwm_frequency_hz=self.pwm_frequency_hz, pulse_at_0_deg_us=self.pulse_at_0_deg_us)
        if not self.pulse_at_0_deg_us < self.pulse_at_180_deg_us:
            raise ConfigError("electrical.servo: pulse_at_0_deg_us must be < pulse_at_180_deg_us")
        _within("electrical.servo", "pulse_at_180_deg_us", self.pulse_at_180_deg_us, 1, _UINT16_MAX)
        period_us = _US_PER_S / self.pwm_frequency_hz
        if not self.pulse_at_180_deg_us < period_us:
            raise ConfigError(
                f"electrical.servo: pulse_at_180_deg_us ({self.pulse_at_180_deg_us}) must be shorter than the PWM period "
                f"({period_us:g} us at {self.pwm_frequency_hz} Hz)"
            )
        if not 0 <= self.angle_min_deg < self.angle_max_deg <= _SERVO_SPAN_DEG:
            raise ConfigError(
                "electrical.servo: need 0 <= angle_min_deg < angle_max_deg <= 180 (the pulses map 0 to 180 degrees), got "
                f"{self.angle_min_deg!r} and {self.angle_max_deg!r}"
            )
        _within("electrical.servo", "pwm_resolution_bits", self.pwm_resolution_bits, 1, _ESP32_LEDC_MAX_RESOLUTION_BITS)
        _within("electrical.servo", "ledc_channel", self.ledc_channel, 0, _ESP32_LEDC_CHANNELS - 1)


@dataclass(frozen=True)
class ElectricalConfig:
    tb6600: Tb6600Config
    limit_switches: LimitSwitchConfig
    ads1115: Ads1115Config
    as5600: As5600Config
    z_axis: ZAxisConfig
    servo: ServoConfig

    def __post_init__(self) -> None:
        if not self.as5600.vdd_min_v < self.ads1115.pga_full_scale_v:
            raise ConfigError(
                f"electrical.as5600.vdd_min_v ({self.as5600.vdd_min_v}) must be below electrical.ads1115.pga_full_scale_v "
                f"({self.ads1115.pga_full_scale_v}): the ADS1115 must be able to read Vdd"
            )


# --------------------------------------------------------------------------- #
# Serial link, timeouts, motion
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class SerialConfig:
    baud: int
    port: Optional[str]
    rx_buffer_bytes: int
    max_line_bytes: int
    max_response_bytes: int
    queue_depth: int

    def __post_init__(self) -> None:
        _positive("serial", baud=self.baud)
        _within("serial", "baud", self.baud, 1, _UINT32_MAX)
        if self.port is not None and not self.port.strip():
            raise ConfigError("serial.port must be a non-empty string or null")
        _within("serial", "rx_buffer_bytes", self.rx_buffer_bytes, 1, _UINT16_MAX)
        _within("serial", "max_line_bytes", self.max_line_bytes, 1, _UINT16_MAX)
        _within("serial", "max_response_bytes", self.max_response_bytes, 1, _UINT16_MAX)
        _within("serial", "queue_depth", self.queue_depth, 1, _UINT8_MAX)
        if self.rx_buffer_bytes < self.max_line_bytes:
            raise ConfigError("serial.rx_buffer_bytes must hold at least one full line (>= max_line_bytes)")


@dataclass(frozen=True)
class TimeoutsConfig:
    heartbeat_timeout_ms: int
    thread_join_ms: int

    def __post_init__(self) -> None:
        _positive("timeouts", heartbeat_timeout_ms=self.heartbeat_timeout_ms, thread_join_ms=self.thread_join_ms)
        _within("timeouts", "heartbeat_timeout_ms", self.heartbeat_timeout_ms, 1, _UINT32_MAX)


@dataclass(frozen=True)
class JointLimitsConfig:
    alpha_min_deg: Optional[float]
    alpha_max_deg: Optional[float]
    beta_min_deg: Optional[float]
    beta_max_deg: Optional[float]

    def __post_init__(self) -> None:
        values = (self.alpha_min_deg, self.alpha_max_deg, self.beta_min_deg, self.beta_max_deg)
        if all(v is None for v in values):
            return
        if any(v is None for v in values):
            raise ConfigError("motion.joint_limits: set all four limits or none of them")
        if not self.alpha_min_deg < self.alpha_max_deg or not self.beta_min_deg < self.beta_max_deg:  # type: ignore[operator]
            raise ConfigError("motion.joint_limits: each minimum must be below its maximum")

    @property
    def configured(self) -> bool:
        return self.alpha_min_deg is not None


@dataclass(frozen=True)
class MotionConfig:
    max_speed_deg_s: Optional[float]
    max_accel_deg_s2: Optional[float]
    direction_change_delay_us: Optional[int]
    step_loss_threshold_deg: float
    home_joints_timeout_ms: float
    trajectory_step_mm: float
    singularity_margin_deg: float
    joint_limits: JointLimitsConfig
    bench_move_without_homing: bool
    jog_max_step_deg: Optional[float]  # the largest step of one JOG (SPEC 5.1); None = every JOG is refused

    def __post_init__(self) -> None:
        _optional_positive(
            "motion",
            max_speed_deg_s=self.max_speed_deg_s,
            max_accel_deg_s2=self.max_accel_deg_s2,
            direction_change_delay_us=self.direction_change_delay_us,
            jog_max_step_deg=self.jog_max_step_deg,
        )
        if self.direction_change_delay_us is not None:
            _within("motion", "direction_change_delay_us", self.direction_change_delay_us, 1, _UINT16_MAX)
        _positive(
            "motion",
            step_loss_threshold_deg=self.step_loss_threshold_deg,
            home_joints_timeout_ms=self.home_joints_timeout_ms,
            trajectory_step_mm=self.trajectory_step_mm,
        )
        if not 0.0 <= self.singularity_margin_deg < _MAX_SINGULARITY_MARGIN_DEG:
            raise ConfigError(f"motion.singularity_margin_deg must be in [0, 90), got {self.singularity_margin_deg}")


@dataclass(frozen=True)
class FirmwareConfig:
    version: str

    def __post_init__(self) -> None:
        if not self.version or any(ch.isspace() or ch == "=" for ch in self.version):
            raise ConfigError("firmware.version must be one token: no spaces and no '='")


# --------------------------------------------------------------------------- #
# PC side: Robot Commander, serial link, simulator
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class CommanderConfig:
    move_speed_deg_s: Optional[float]
    jog_speed_deg_s: Optional[float]
    acceleration_deg_s2: Optional[float]
    ping_interval_ms: Optional[float]
    grip_settle_ms: Optional[float]
    start_tolerance_deg: Optional[float]
    reply_timeout_ms: Optional[float]
    done_timeout_ms: Optional[float]
    send_timeout_ms: Optional[float]
    queue_retry_ms: Optional[float]
    queue_full_timeout_ms: Optional[float]
    clock_poll_ms: float

    def __post_init__(self) -> None:
        _optional_positive(
            "commander",
            move_speed_deg_s=self.move_speed_deg_s,
            jog_speed_deg_s=self.jog_speed_deg_s,
            acceleration_deg_s2=self.acceleration_deg_s2,
            ping_interval_ms=self.ping_interval_ms,
            start_tolerance_deg=self.start_tolerance_deg,
            reply_timeout_ms=self.reply_timeout_ms,
            done_timeout_ms=self.done_timeout_ms,
            send_timeout_ms=self.send_timeout_ms,
            queue_retry_ms=self.queue_retry_ms,
            queue_full_timeout_ms=self.queue_full_timeout_ms,
        )
        _positive("commander", clock_poll_ms=self.clock_poll_ms)
        if self.grip_settle_ms is not None and self.grip_settle_ms < 0:
            raise ConfigError(f"commander.grip_settle_ms must be >= 0 or null, got {self.grip_settle_ms}")

    def unset(self) -> tuple[str, ...]:
        """The keys the Robot Commander needs that have no value (null) yet."""
        needed = (
            "move_speed_deg_s",
            "ping_interval_ms",
            "grip_settle_ms",
            "start_tolerance_deg",
            "reply_timeout_ms",
            "done_timeout_ms",
            "send_timeout_ms",
            "queue_retry_ms",
            "queue_full_timeout_ms",
        )
        return tuple(f"commander.{name}" for name in needed if getattr(self, name) is None)


@dataclass(frozen=True)
class LinkConfig:
    max_in_flight: int
    read_poll_ms: float
    reply_timeout_ms: float
    write_timeout_ms: Optional[float]
    reconnect_interval_ms: Optional[float]
    reconnect_max_attempts: Optional[int]
    raw_preview_bytes: int

    def __post_init__(self) -> None:
        _positive(
            "link",
            max_in_flight=self.max_in_flight,
            read_poll_ms=self.read_poll_ms,
            reply_timeout_ms=self.reply_timeout_ms,
            raw_preview_bytes=self.raw_preview_bytes,
        )
        _optional_positive("link", write_timeout_ms=self.write_timeout_ms, reconnect_interval_ms=self.reconnect_interval_ms)
        if self.reconnect_max_attempts is not None:
            if self.reconnect_max_attempts < 1:
                raise ConfigError("link.reconnect_max_attempts must be >= 1 or null")
            if self.reconnect_interval_ms is None:
                raise ConfigError("link.reconnect_max_attempts needs link.reconnect_interval_ms (without it the link does not reconnect)")


@dataclass(frozen=True)
class SimulatorConfig:
    firmware_version: str
    poll_ms: float
    home_joints_ms: Optional[float]
    initial_alpha_deg: Optional[float]
    initial_beta_deg: Optional[float]
    initial_z: str

    def __post_init__(self) -> None:
        if not self.firmware_version or any(ch.isspace() for ch in self.firmware_version):
            raise ConfigError("simulator.firmware_version must be one token")
        _positive("simulator", poll_ms=self.poll_ms)
        if self.home_joints_ms is not None and self.home_joints_ms < 0:
            raise ConfigError("simulator.home_joints_ms must be >= 0 or null")
        if (self.initial_alpha_deg is None) != (self.initial_beta_deg is None):
            raise ConfigError("simulator: set initial_alpha_deg and initial_beta_deg together or leave both null")
        if self.initial_z not in ("TOP", "BOTTOM"):
            raise ConfigError(f"simulator.initial_z must be TOP or BOTTOM, got {self.initial_z!r}")


# --------------------------------------------------------------------------- #
# Chess engine
# --------------------------------------------------------------------------- #

UciOptions = Mapping[str, Union[bool, int, str]]


@dataclass(frozen=True)
class DifficultyModeConfig:
    options: UciOptions
    think_time_ms: float
    max_depth: Optional[int]

    def __post_init__(self) -> None:
        _positive("engine.modes", think_time_ms=self.think_time_ms)
        if self.max_depth is not None and self.max_depth < 1:
            raise ConfigError("engine.modes: max_depth must be null or an integer >= 1")


@dataclass(frozen=True)
class ModesConfig:
    """The five difficulty modes (SPEC 9); the set is fixed, only their values change."""

    beginner: DifficultyModeConfig
    amateur: DifficultyModeConfig
    player: DifficultyModeConfig
    master: DifficultyModeConfig
    grandmaster: DifficultyModeConfig

    def as_dict(self) -> dict[str, DifficultyModeConfig]:
        return {key: getattr(self, key) for key in _ENGINE_MODE_KEYS}


@dataclass(frozen=True)
class EngineSettings:
    path: str
    answer_margin_ms: float
    max_restarts: int
    default_mode: str
    default_options: UciOptions
    modes: ModesConfig

    def __post_init__(self) -> None:
        if not self.path.strip():
            raise ConfigError("engine.path must be a non-empty string")
        object.__setattr__(self, "path", self.path.strip())  # surrounding blanks of a hand-edited value never count
        _positive("engine", answer_margin_ms=self.answer_margin_ms)
        if self.max_restarts < 0:
            raise ConfigError("engine.max_restarts must be an integer >= 0")
        if self.default_mode not in _ENGINE_MODE_KEYS:
            raise ConfigError(f"engine.default_mode must be one of {list(_ENGINE_MODE_KEYS)}, got {self.default_mode!r}")


# --------------------------------------------------------------------------- #
# Grasp angles, layout, paths, logging
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class CloseAnglesConfig:
    P: float
    N: float
    B: float
    R: float
    Q: float
    K: float


@dataclass(frozen=True)
class GraspConfig:
    open_deg: float
    close_deg: CloseAnglesConfig

    def __post_init__(self) -> None:
        angles = {"open_deg": self.open_deg, **{f"close_deg.{f.name}": getattr(self.close_deg, f.name) for f in dataclasses.fields(self.close_deg)}}
        for name, value in angles.items():
            if value < 0:
                raise ConfigError(f"grasp.{name} must be a finite number >= 0, got {value!r}")


@dataclass(frozen=True)
class GridConfig:
    """A rectangular grid of slots, x-major: every y of the first x, then the next x, ..."""

    x_mm: tuple[float, ...]
    y_mm: tuple[float, ...]

    def __post_init__(self) -> None:
        if not self.x_mm or not self.y_mm:
            raise ConfigError("layout: a slot grid needs at least one x and one y")

    def slots(self) -> tuple[tuple[float, float], ...]:
        return tuple((x, y) for x in self.x_mm for y in self.y_mm)


@dataclass(frozen=True)
class ParkConfig:
    x_mm: float
    y_mm: float

    @property
    def xy_mm(self) -> tuple[float, float]:
        return (self.x_mm, self.y_mm)


@dataclass(frozen=True)
class LayoutConfig:
    capture_slots: GridConfig
    reserve_slots: GridConfig
    park: ParkConfig
    reserve_pieces: tuple[str, ...]

    def __post_init__(self) -> None:
        bad = [p for p in self.reserve_pieces if p not in _RESERVE_PIECE_SYMBOLS]
        if bad:
            raise ConfigError(f"layout.reserve_pieces: a reserve slot holds Q, R, B or N, got {bad}")
        wanted = len(self.reserve_slots.slots())
        if len(self.reserve_pieces) != wanted:
            raise ConfigError(f"layout.reserve_pieces must name the piece of each of the {wanted} reserve slots, got {len(self.reserve_pieces)}")


@dataclass(frozen=True)
class CorrectionMapConfig:
    file: str
    max_offset_mm: float
    learn_gain: float

    def __post_init__(self) -> None:
        if not self.file.strip():
            raise ConfigError("correction_map.file must be a non-empty string")
        _positive("correction_map", max_offset_mm=self.max_offset_mm, learn_gain=self.learn_gain)
        if self.learn_gain > 1:
            raise ConfigError(f"correction_map.learn_gain must be within (0, 1], got {self.learn_gain}")


@dataclass(frozen=True)
class PathsConfig:
    games_dir: str
    fen_file: str
    pgn_file: str
    pending_file: str
    zones_file: str

    def __post_init__(self) -> None:
        for name in ("games_dir", "fen_file", "pgn_file", "pending_file", "zones_file"):
            if not getattr(self, name).strip():
                raise ConfigError(f"paths.{name} must be a non-empty string")
        for name in ("fen_file", "pgn_file", "pending_file", "zones_file"):
            if any(sep in getattr(self, name) for sep in ("/", "\\")):
                raise ConfigError(f"paths.{name} is a file name inside games_dir, not a path")


@dataclass(frozen=True)
class LoggingConfig:
    max_bytes: int
    backup_count: int

    def __post_init__(self) -> None:
        _positive("logging", max_bytes=self.max_bytes)
        if self.backup_count < 0:
            raise ConfigError("logging.backup_count must be >= 0")


# --------------------------------------------------------------------------- #
# Vision (phase 6)
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class CameraConfig:
    device_index: Optional[int]
    frame_width_px: int
    frame_height_px: int
    fps_hz: float
    lost_frame_timeout_ms: float
    reopen_interval_ms: float
    read_poll_ms: float
    lock_auto_adjust: bool
    lock_after_frames: int
    exposure: Optional[float]  # backend units; None = keep what the automatic exposure settled on
    white_balance_temperature: Optional[float]  # backend units (usually kelvin); None = keep the settled value
    focus: Optional[float]  # backend units; None = keep what the autofocus settled on

    def __post_init__(self) -> None:
        if self.device_index is not None and self.device_index < 0:
            raise ConfigError("vision.camera.device_index must be >= 0 or null")
        if self.lock_after_frames < 0:
            raise ConfigError("vision.camera.lock_after_frames must be >= 0")
        if self.white_balance_temperature is not None and self.white_balance_temperature <= 0:
            raise ConfigError("vision.camera.white_balance_temperature must be > 0 or null")
        if self.focus is not None and self.focus < 0:
            raise ConfigError("vision.camera.focus must be >= 0 or null")
        _positive(
            "vision.camera",
            frame_width_px=self.frame_width_px,
            frame_height_px=self.frame_height_px,
            fps_hz=self.fps_hz,
            lost_frame_timeout_ms=self.lost_frame_timeout_ms,
            reopen_interval_ms=self.reopen_interval_ms,
            read_poll_ms=self.read_poll_ms,
        )


@dataclass(frozen=True)
class IntrinsicsConfig:
    pattern_columns: int
    pattern_rows: int
    square_mm: float
    min_poses: int
    min_pose_change_px: float
    max_rms_px: float

    def __post_init__(self) -> None:
        if self.pattern_columns < 2 or self.pattern_rows < 2 or self.pattern_columns == self.pattern_rows:
            raise ConfigError(
                "vision.calibration.intrinsics.pattern_columns and pattern_rows must both be >= 2 and different "
                "(a square pattern has no single orientation)"
            )
        if self.min_poses < 1:
            raise ConfigError("vision.calibration.intrinsics.min_poses must be >= 1")
        _positive("vision.calibration.intrinsics", square_mm=self.square_mm, max_rms_px=self.max_rms_px)
        if self.min_pose_change_px < 0:
            raise ConfigError("vision.calibration.intrinsics.min_pose_change_px must be >= 0")


@dataclass(frozen=True)
class CalibrationConfig:
    dir: str
    file: str
    empty_file: str
    corner_margin_squares: float
    intrinsics: IntrinsicsConfig

    def __post_init__(self) -> None:
        if not self.dir.strip() or not self.file.strip() or not self.empty_file.strip():
            raise ConfigError("vision.calibration.dir, file and empty_file must be non-empty strings")
        for name in ("file", "empty_file"):
            if any(sep in getattr(self, name) for sep in ("/", "\\")):
                raise ConfigError(f"vision.calibration.{name} is a file name inside dir, not a path")
        if self.file == self.empty_file:
            raise ConfigError("vision.calibration.file and empty_file must be different files")
        if self.corner_margin_squares < 0:
            raise ConfigError("vision.calibration.corner_margin_squares must be >= 0")


@dataclass(frozen=True)
class YoloConfig:
    model_file: Optional[str]
    classes_file: str
    min_confidence: float
    trusted_confidence: float

    def __post_init__(self) -> None:
        if self.model_file is not None and not self.model_file.strip():
            raise ConfigError("vision.yolo.model_file must be a non-empty string or null")
        if not self.classes_file.strip():
            raise ConfigError("vision.yolo.classes_file must be a non-empty string")
        for name in ("min_confidence", "trusted_confidence"):
            _within_unit("vision.yolo", name, getattr(self, name))
        if self.trusted_confidence < self.min_confidence:
            raise ConfigError("vision.yolo.trusted_confidence must not be below min_confidence")


@dataclass(frozen=True)
class FallbackConfig:
    warp_square_px: int
    center_crop_percent: float
    occupied_min_difference: float
    white_min_brightness: float

    def __post_init__(self) -> None:
        _positive("vision.fallback", warp_square_px=self.warp_square_px)
        if not 0 < self.center_crop_percent <= 100:
            raise ConfigError(f"vision.fallback.center_crop_percent must be in (0, 100], got {self.center_crop_percent}")
        _within_unit("vision.fallback", "occupied_min_difference", self.occupied_min_difference)
        _within_unit("vision.fallback", "white_min_brightness", self.white_min_brightness)


@dataclass(frozen=True)
class MoveDetectorConfig:
    max_mismatch_squares: int
    min_trusted_squares: int
    score_margin_squares: int
    stable_frames: int
    no_match_warn_ms: float

    def __post_init__(self) -> None:
        if self.max_mismatch_squares < 0:
            raise ConfigError("vision.move_detector.max_mismatch_squares must be >= 0")
        if self.score_margin_squares < 1:
            raise ConfigError("vision.move_detector.score_margin_squares must be >= 1 (two hypotheses may not tie)")
        _positive("vision.move_detector", min_trusted_squares=self.min_trusted_squares, stable_frames=self.stable_frames,
                  no_match_warn_ms=self.no_match_warn_ms)


@dataclass(frozen=True)
class VisionConfig:
    camera: CameraConfig
    calibration: CalibrationConfig
    yolo: YoloConfig
    fallback: FallbackConfig
    move_detector: MoveDetectorConfig


# --------------------------------------------------------------------------- #
# Desktop GUI (phase 7)
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class GuiWindowConfig:
    min_width_px: int
    min_height_px: int

    def __post_init__(self) -> None:
        _positive("gui.window", min_width_px=self.min_width_px, min_height_px=self.min_height_px)


@dataclass(frozen=True)
class GuiFontConfig:
    base_px: int
    title_px: int
    coordinate_px: int

    def __post_init__(self) -> None:
        _positive("gui.font", base_px=self.base_px, title_px=self.title_px, coordinate_px=self.coordinate_px)


@dataclass(frozen=True)
class GuiBoardConfig:
    min_square_px: int
    margin_px: int
    highlight_pen_px: int
    piece_scale: float

    def __post_init__(self) -> None:
        _positive("gui.board", min_square_px=self.min_square_px, margin_px=self.margin_px, highlight_pen_px=self.highlight_pen_px)
        if not 0 < self.piece_scale <= 1:
            raise ConfigError(f"gui.board.piece_scale must be in (0, 1], got {self.piece_scale}")


@dataclass(frozen=True)
class GuiCameraViewConfig:
    min_width_px: int
    refresh_ms: float
    overlay_pen_px: int
    corner_marker_px: int

    def __post_init__(self) -> None:
        _positive(
            "gui.camera_view",
            min_width_px=self.min_width_px,
            refresh_ms=self.refresh_ms,
            overlay_pen_px=self.overlay_pen_px,
            corner_marker_px=self.corner_marker_px,
        )


@dataclass(frozen=True)
class GuiPanelConfig:
    width_px: int
    estop_height_px: int
    move_list_min_px: int

    def __post_init__(self) -> None:
        _positive("gui.panel", width_px=self.width_px, estop_height_px=self.estop_height_px, move_list_min_px=self.move_list_min_px)


@dataclass(frozen=True)
class GuiStatusConfig:
    message_ms: float

    def __post_init__(self) -> None:
        _positive("gui.status", message_ms=self.message_ms)


@dataclass(frozen=True)
class GuiLogConfig:
    max_lines: int

    def __post_init__(self) -> None:
        _positive("gui.log", max_lines=self.max_lines)


@dataclass(frozen=True)
class GuiMaintenanceConfig:
    jog_steps_deg: tuple[float, ...]
    jog_z_steps_mm: tuple[float, ...]
    offset_steps_mm: tuple[float, ...]

    def __post_init__(self) -> None:
        for name in ("jog_steps_deg", "jog_z_steps_mm", "offset_steps_mm"):
            values = getattr(self, name)
            if not values or any(v <= 0 for v in values):
                raise ConfigError(f"gui.maintenance.{name} needs at least one step and every step must be > 0")


@dataclass(frozen=True)
class GuiDemoConfig:
    step_ms: float

    def __post_init__(self) -> None:
        if self.step_ms < 0:
            raise ConfigError(f"gui.demo.step_ms must be >= 0, got {self.step_ms}")


@dataclass(frozen=True)
class GuiAnnounceConfig:
    """The banners drawn over the virtual board: check, and the end of the game (with confetti for a win)."""

    check_ms: float
    fade_ms: float
    title_px: int
    confetti_count: int
    confetti_ms: float
    frame_ms: float

    def __post_init__(self) -> None:
        _positive(
            "gui.announce", check_ms=self.check_ms, fade_ms=self.fade_ms, title_px=self.title_px,
            confetti_ms=self.confetti_ms, frame_ms=self.frame_ms,
        )
        if self.confetti_count < 0:
            raise ConfigError(f"gui.announce.confetti_count must be >= 0, got {self.confetti_count}")


@dataclass(frozen=True)
class GuiToolsConfig:
    field_width_px: int

    def __post_init__(self) -> None:
        _positive("gui.tools", field_width_px=self.field_width_px)


@dataclass(frozen=True)
class GuiSettingsTabConfig:
    nav_width_px: int
    value_width_px: int

    def __post_init__(self) -> None:
        _positive("gui.settings_tab", nav_width_px=self.nav_width_px, value_width_px=self.value_width_px)


@dataclass(frozen=True)
class GuiConfig:
    window: GuiWindowConfig
    font: GuiFontConfig
    board: GuiBoardConfig
    camera_view: GuiCameraViewConfig
    panel: GuiPanelConfig
    status: GuiStatusConfig
    log: GuiLogConfig
    demo: GuiDemoConfig
    announce: GuiAnnounceConfig
    tools: GuiToolsConfig
    settings_tab: GuiSettingsTabConfig
    maintenance: GuiMaintenanceConfig


# --------------------------------------------------------------------------- #
# Root
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class Settings:
    """Everything in config/settings.yaml (plus the optional local overlay)."""

    assumed: tuple[str, ...]
    geometry: GeometryConfig
    drive: DriveConfig
    pins: PinsConfig
    electrical: ElectricalConfig
    serial: SerialConfig
    timeouts: TimeoutsConfig
    motion: MotionConfig
    firmware: FirmwareConfig
    commander: CommanderConfig
    link: LinkConfig
    simulator: SimulatorConfig
    engine: EngineSettings
    grasp: GraspConfig
    layout: LayoutConfig
    correction_map: CorrectionMapConfig
    vision: VisionConfig
    gui: GuiConfig
    paths: PathsConfig
    logging: LoggingConfig
    # Where engine.path came from. Not a key of the file.
    path_source: PathSource = field(default=PathSource.SETTINGS_FILE, metadata={"yaml": False})

    def __post_init__(self) -> None:
        if len(set(self.assumed)) != len(self.assumed):
            raise ConfigError("assumed lists a key twice")
        for dotted in self.assumed:
            node: Any = self
            for part in dotted.split("."):
                if isinstance(node, MappingABC):
                    if part not in node:
                        raise ConfigError(f"assumed entry {dotted!r} does not match any settings key")
                    node = node[part]
                elif dataclasses.is_dataclass(node) and hasattr(node, part) and part != "assumed":
                    node = getattr(node, part)
                else:
                    raise ConfigError(f"assumed entry {dotted!r} does not match any settings key")
        if self.link.max_in_flight > self.serial.queue_depth:
            raise ConfigError(
                f"link.max_in_flight ({self.link.max_in_flight}) must not exceed serial.queue_depth ({self.serial.queue_depth})"
            )
        self._check_sensor_window_covers_joint_limits()
        for name in ("move_speed_deg_s", "jog_speed_deg_s"):
            speed, ceiling = getattr(self.commander, name), self.motion.max_speed_deg_s
            if speed is not None and ceiling is not None and speed > ceiling:
                raise ConfigError(f"commander.{name} ({speed:g}) must not exceed motion.max_speed_deg_s ({ceiling:g}): the firmware would refuse the MOVE")
        jog_cap = self.motion.jog_max_step_deg
        if jog_cap is not None and any(step > jog_cap for step in self.gui.maintenance.jog_steps_deg):
            raise ConfigError(
                f"every gui.maintenance.jog_steps_deg must fit under motion.jog_max_step_deg ({jog_cap:g}): the firmware would refuse the JOG"
            )
        if self.correction_map.max_offset_mm >= self.geometry.square_size_mm / 2:
            raise ConfigError(
                f"correction_map.max_offset_mm ({self.correction_map.max_offset_mm:g}) must stay below half a square "
                f"({self.geometry.square_size_mm / 2:g} mm)"
            )
        ping = self.commander.ping_interval_ms
        if ping is not None and not ping < self.timeouts.heartbeat_timeout_ms:
            raise ConfigError(
                f"commander.ping_interval_ms ({ping:g}) must stay below timeouts.heartbeat_timeout_ms "
                f"({self.timeouts.heartbeat_timeout_ms})"
            )

    def _check_sensor_window_covers_joint_limits(self) -> None:
        """theta = k * r * 360 + b only covers one turn: every joint angle the limits allow must be inside it.

        A joint whose real angle is outside the window reads one turn off (beta = -19 deg with b = 0 reads ~341 deg), and HOME
        would then set the step origin one turn off. r is only valid between r_fault_low and r_fault_high, so that is the
        window; the sensor system error is added to the limits as a margin.
        """
        limits = self.motion.joint_limits
        if not limits.configured:
            return
        enc = self.electrical.as5600
        joints = (
            ("alpha", enc.joint1_alpha_k, enc.joint1_alpha_b_deg, limits.alpha_min_deg, limits.alpha_max_deg),
            ("beta", enc.joint2_beta_k, enc.joint2_beta_b_deg, limits.beta_min_deg, limits.beta_max_deg),
        )
        for name, k, b, low, high in joints:
            ends = (k * enc.r_fault_low * _DEGREES_PER_TURN + b, k * enc.r_fault_high * _DEGREES_PER_TURN + b)
            window_low, window_high = min(ends), max(ends)
            need_low, need_high = low - enc.system_error_deg, high + enc.system_error_deg  # type: ignore[operator]
            if need_low < window_low or need_high > window_high:
                raise ConfigError(
                    f"electrical.as5600: the sensor window of joint {name} ({window_low:g} .. {window_high:g} deg, from "
                    f"k={k:g}, b={b:g} and r in {enc.r_fault_low:g} .. {enc.r_fault_high:g}) does not cover its joint limits "
                    f"{low:g} .. {high:g} deg plus system_error_deg ({enc.system_error_deg:g}); change b (or k) so that it does"
                )

    def is_assumed(self, dotted: str) -> bool:
        """True when ``dotted`` itself, or the section it is in, is listed in ``assumed``."""
        return any(dotted == entry or dotted.startswith(entry + ".") for entry in self.assumed)

    def assumed_under(self, prefix: str) -> tuple[str, ...]:
        """The assumed keys of one section (``prefix`` itself or anything below it)."""
        return tuple(entry for entry in self.assumed if entry == prefix or entry.startswith(prefix + "."))

    def resolve_path(self, relative: str) -> Path:
        """``relative`` from settings, made absolute against the repository root."""
        return REPO_ROOT / relative

    @property
    def calibration_path(self) -> Path:
        return self.resolve_path(self.vision.calibration.dir) / self.vision.calibration.file

    @property
    def empty_image_path(self) -> Path:
        return self.resolve_path(self.vision.calibration.dir) / self.vision.calibration.empty_file

    @property
    def correction_map_path(self) -> Path:
        return self.resolve_path(self.correction_map.file)

    @property
    def games_dir(self) -> Path:
        return self.resolve_path(self.paths.games_dir)


# --------------------------------------------------------------------------- #
# Typed building
# --------------------------------------------------------------------------- #


def _join(parent: str, name: str) -> str:
    return f"{parent}.{name}" if parent else name


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _coerce(tp: Any, value: Any, path: str) -> Any:
    """Validate ``value`` against the dataclass field type ``tp``."""
    origin = get_origin(tp)
    if origin is Union:
        args = [a for a in get_args(tp) if a is not type(None)]
        if value is None and len(args) < len(get_args(tp)):
            return None
        if len(args) == 1:
            return _coerce(args[0], value, path)
        if get_args(tp) == (bool, int, str) or set(args) == {bool, int, str}:  # one UCI option value
            if isinstance(value, (bool, int, str)):
                return value
            raise ConfigError(f"{path}: expected a bool, int or string, got {type(value).__name__} ({value!r})")
        raise TypeError(f"unsupported config field type {tp!r} at {path}")
    if dataclasses.is_dataclass(tp):
        return _build(tp, value, path)
    if origin is tuple and len(get_args(tp)) == 2 and get_args(tp)[1] is Ellipsis:
        if not isinstance(value, (list, tuple)):
            raise ConfigError(f"{path}: expected a list, got {type(value).__name__} ({value!r})")
        return tuple(_coerce(get_args(tp)[0], item, f"{path}[{i}]") for i, item in enumerate(value))
    if origin in (MappingABC, dict):  # free-form UCI options: any names, typed values
        if not isinstance(value, MappingABC):
            raise ConfigError(f"{path}: expected a mapping, got {type(value).__name__} ({value!r})")
        item_type = get_args(tp)[1]
        return MappingProxyType({str(k): _coerce(item_type, v, _join(path, str(k))) for k, v in value.items()})
    if tp is bool:
        if isinstance(value, bool):
            return value
    elif tp is int:
        if isinstance(value, int) and not isinstance(value, bool):
            return value
    elif tp is float:
        if _is_number(value):
            number = float(value)
            if not math.isfinite(number):
                raise ConfigError(f"{path}: must be a finite number, got {value!r}")
            return number
    elif tp is str:
        if isinstance(value, str):
            return value
    else:
        raise TypeError(f"unsupported config field type {tp!r} at {path}")
    expected = getattr(tp, "__name__", str(tp))
    raise ConfigError(f"{path}: expected {expected}, got {type(value).__name__} ({value!r})")


def _build(cls: type, data: Any, path: str) -> Any:
    where = path or "<root>"
    if not isinstance(data, MappingABC):
        raise ConfigError(f"{where}: expected a mapping, got {type(data).__name__}")
    fields = [f for f in dataclasses.fields(cls) if f.metadata.get("yaml", True)]
    names = {f.name for f in fields}
    keys = {str(key) for key in data}
    if unknown := sorted(keys - names):
        raise ConfigError(f"{where}: unknown key(s) {unknown}")
    if missing := sorted(names - keys):
        raise ConfigError(f"{where}: missing key(s) {missing}")
    hints = get_type_hints(cls)
    kwargs = {f.name: _coerce(hints[f.name], data[f.name], _join(path, f.name)) for f in fields}
    return cls(**kwargs)


# --------------------------------------------------------------------------- #
# Loading and the local overlay
# --------------------------------------------------------------------------- #


def _read_yaml(path: Path, what: str) -> Any:
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as exc:
        raise ConfigError(f"cannot read {what} {path}: {exc}") from exc
    try:
        return yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise ConfigError(f"{what} {path} is not valid YAML: {exc}") from exc


def load_raw(path: str | Path | None = None) -> dict[str, Any]:
    """The parsed settings.yaml as plain data (no overlay, no validation): for the generators and the tests."""
    source = Path(path) if path is not None else DEFAULT_SETTINGS_PATH
    raw = _read_yaml(source, "settings file")
    if not isinstance(raw, dict):
        raise ConfigError(f"settings file {source}: expected a mapping at the top level")
    return raw


# The only keys config/local.yaml may override: the per-machine values (SPEC 2, rule 7). Everything else (joint limits, speeds,
# grasp angles, Z timing, ...) is committed in settings.yaml, and the firmware headers are generated from that committed file alone:
# an overlay on one of them would make the PC and the firmware disagree about a safety limit without any error.
LOCAL_OVERLAY_KEYS: frozenset[str] = frozenset({"engine.path", "serial.port"})


def _is_opaque(dotted: str) -> bool:
    """UCI option sets are replaced as a whole by an overlay, never merged key by key."""
    return dotted in _UCI_OPTIONS_PATHS or (dotted.startswith("engine.modes.") and dotted.endswith(".options"))


def _merge(base: Mapping[str, Any], overlay: Any, path: str) -> dict[str, Any]:
    where = path or "<root>"
    if not isinstance(overlay, MappingABC):
        raise ConfigError(f"{where}: expected a mapping, got {type(overlay).__name__}")
    merged = dict(base)
    for key, value in overlay.items():
        key = str(key)
        dotted = _join(path, key)
        if key not in base:
            raise ConfigError(f"{where}: unknown key {key!r} (an overlay only overrides keys of settings.yaml)")
        if not path and key == "assumed":
            raise ConfigError("assumed cannot be set in the local overlay: it records what is not confirmed on the hardware")
        if isinstance(base[key], MappingABC) and not _is_opaque(dotted):
            merged[key] = _merge(base[key], value, dotted)
        else:
            if dotted not in LOCAL_OVERLAY_KEYS:
                allowed = ", ".join(sorted(LOCAL_OVERLAY_KEYS))
                raise ConfigError(
                    f"{dotted}: the local overlay may only override the per-machine keys ({allowed}); "
                    "every other value is set in config/settings.yaml, which the firmware headers are generated from"
                )
            merged[key] = value
    return merged


def load_settings(
    path: str | Path | None = None,
    *,
    local_path: str | Path | None = None,
    environ: Optional[Mapping[str, str]] = None,
    overlay: bool = True,
) -> Settings:
    """Load and validate settings.yaml (default: config/settings.yaml), then apply the overlay and the environment.

    ``local_path`` is the overlay file (default: config/local.yaml; a missing file overlays nothing, a broken one is an
    error). ``environ`` defaults to the real environment; both exist so tests and callers do not depend on the machine.
    ``overlay=False`` returns the committed file alone, ignoring config/local.yaml and STOCKFISH_PATH: the generators
    use it, so a generated header never depends on the machine it was generated on.
    """
    source = Path(path) if path is not None else DEFAULT_SETTINGS_PATH
    raw = load_raw(source)
    base = _build(Settings, raw, "")  # settings.yaml alone must be valid, whatever the overlay says

    if not overlay:
        return base
    overlay_path = Path(local_path) if local_path is not None else DEFAULT_LOCAL_PATH
    settings = base
    path_source = PathSource.SETTINGS_FILE
    if overlay_path.exists():
        overlay = _read_yaml(overlay_path, "local overlay")
        if overlay is not None:  # an empty file overrides nothing
            try:
                settings = _build(Settings, _merge(raw, overlay, ""), "")
            except ConfigError as exc:
                raise ConfigError(f"{overlay_path}: {exc}") from exc
            if isinstance(overlay, MappingABC) and "path" in (overlay.get("engine") or {}):
                path_source = PathSource.LOCAL_FILE
            logger.info("Applied the local overlay %s", overlay_path)

    env = os.environ if environ is None else environ
    from_env = env.get(STOCKFISH_PATH_ENV, "").strip()
    if from_env:
        settings = dataclasses.replace(settings, engine=dataclasses.replace(settings.engine, path=from_env))
        path_source = PathSource.ENVIRONMENT
    if path_source is not PathSource.SETTINGS_FILE:
        logger.info(
            "Engine path %r comes from %s (it overrides %r from %s)",
            settings.engine.path, path_source.value, base.engine.path, source.name,
        )
    settings = dataclasses.replace(settings, path_source=path_source)
    logger.info("Loaded settings from %s (%d assumed value(s))", source, len(settings.assumed))
    return settings


# --------------------------------------------------------------------------- #
# The default settings, cached (for library code that needs a default value)
# --------------------------------------------------------------------------- #

_cache: dict[tuple[Any, ...], Settings] = {}


def _stat_signature(path: Path) -> tuple[str, Optional[int], Optional[int]]:
    try:
        info = path.stat()
    except OSError:
        return (str(path), None, None)
    return (str(path), info.st_mtime_ns, info.st_size)


def get_settings() -> Settings:
    """The default settings (config/settings.yaml, the default overlay, STOCKFISH_PATH), loaded once.

    Library code that needs a default value reads it here instead of parsing the file on every call. The cache is
    keyed on both files' modification time and on STOCKFISH_PATH, so an edit or a monkeypatched overlay path loads
    again. Tests and tools that need a specific file call :func:`load_settings` instead.
    """
    key = (
        _stat_signature(DEFAULT_SETTINGS_PATH),
        _stat_signature(DEFAULT_LOCAL_PATH),
        os.environ.get(STOCKFISH_PATH_ENV, ""),
    )
    cached = _cache.get(key)
    if cached is None:
        _cache.clear()
        cached = _cache[key] = load_settings()
    return cached

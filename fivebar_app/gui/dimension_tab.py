"""The "Kích thước cánh tay" tab: edit the physical dimensions of the five-bar arm, see at once what the arm would still reach, apply
the draft to the simulation, save it into config/settings.yaml.

Defaults: every box starts with the value the program loaded from config/settings.yaml (``geometry.*`` and ``drive.*``), and the
ESP32 pins shown on the right are the ``pins:`` section of the same file (firmware/include/pins.h is generated from it).

A draft is checked by the real loader (``ArmDimensionEditor.preview``) and by ``check_reach`` a moment after each change; the
preview drawing outlines the squares the arm could not use. Applying and saving are possible only while the program is off and the
arm stands still (``can_apply``); what applying means is decided by the window (``on_apply``).
"""

from __future__ import annotations

import html
import logging
from typing import Callable, Optional

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QAbstractSpinBox,
    QDoubleSpinBox,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from desktop_app.utils import theme
from desktop_app.utils.settings import ConfigError, Settings
from fivebar_app.arm_setup import (
    BIN_NAME,
    FIELDS,
    GROUPS,
    REACH_LIMIT,
    REACH_OUT,
    REACH_SINGULAR,
    REST_NAME,
    ArmDimensionEditor,
    ReachReport,
    check_reach,
    values_of,
)
from fivebar_app.gui.arm_view import ArmView
from fivebar_app.gui.strings import tr
from fivebar_app.manual_control import ArmModel, ManualMoveError

logger = logging.getLogger(__name__)

PREVIEW_DELAY_MS = 250
MAX_NAMES = 10
MARK_COLORS = {REACH_OUT: theme.STATUS_ERROR, REACH_SINGULAR: "#f08c2e", REACH_LIMIT: "#b26bff"}
CHANGED_STYLE = f"border: 2px solid {theme.STATUS_WARN};"

ApplyHandler = Callable[[Settings, bool], Optional[str]]  # (settings, saved) -> an error text, or None when applied
Confirmer = Callable[[str], bool]


def _fmt(value: float, decimals: int = 1) -> str:
    return f"{value:.{decimals}f}"


def _point_name(name: str) -> str:
    if name == REST_NAME:
        return tr("dim.point.rest")
    if name == BIN_NAME:
        return tr("dim.point.bin")
    return name


def _names(names: tuple[str, ...]) -> str:
    shown = ", ".join(_point_name(n) for n in names[:MAX_NAMES])
    return shown + (" …" if len(names) > MAX_NAMES else "")


def report_lines(report: ReachReport) -> list[tuple[str, str]]:
    """The reach check as (text, colour) lines for the report box."""
    lines: list[tuple[str, str]] = []
    out, singular, limit = (report.squares_with(s) for s in (REACH_OUT, REACH_SINGULAR, REACH_LIMIT))
    if report.ok:
        lines.append((tr("dim.report.ok"), theme.STATUS_OK))
    if out:
        lines.append((tr("dim.report.unreachable", count=len(out), names=_names(out)), theme.STATUS_ERROR))
    if singular:
        lines.append((tr("dim.report.singular", margin=_fmt(report.margin_required_deg), count=len(singular), names=_names(singular)), MARK_COLORS[REACH_SINGULAR]))
    if limit:
        lines.append((tr("dim.report.limit", count=len(limit), names=_names(limit)), MARK_COLORS[REACH_LIMIT]))
    alpha, beta, mu = report.alpha_range, report.beta_range, report.min_margin_deg
    if alpha is not None and beta is not None and mu is not None:
        lines.append((tr("dim.report.ranges", a_min=_fmt(alpha[0]), a_max=_fmt(alpha[1]), b_min=_fmt(beta[0]), b_max=_fmt(beta[1]), mu=_fmt(mu)), theme.TEXT))
    if report.joint_limits is not None:
        a0, a1, b0, b1 = report.joint_limits
        lines.append((tr("dim.report.limits", a_min=_fmt(a0), a_max=_fmt(a1), b_min=_fmt(b0), b_max=_fmt(b1)), theme.TEXT_MUTED))
    (rx, ry), (bx, by) = report.rest_point, report.bin_point
    lines.append((tr("dim.report.points", rx=_fmt(rx), ry=_fmt(ry), bx=_fmt(bx), by=_fmt(by)), theme.TEXT_MUTED))
    return lines


def pin_lines(settings: Settings) -> list[tuple[str, str]]:
    pins = settings.pins
    return [
        (tr("pin.joint1"), tr("pin.stepper", ena=pins.joint1.ena, dir=pins.joint1.dir, pul=pins.joint1.pul)),
        (tr("pin.joint2"), tr("pin.stepper", ena=pins.joint2.ena, dir=pins.joint2.dir, pul=pins.joint2.pul)),
        (tr("pin.z_motor"), tr("pin.z_values", en=pins.z_motor.en, step=pins.z_motor.step, dir=pins.z_motor.dir)),
        (tr("pin.i2c"), tr("pin.i2c_values", sda=pins.i2c.sda, scl=pins.i2c.scl)),
        (tr("pin.i2c2"), tr("pin.i2c_values", sda=pins.i2c2.sda, scl=pins.i2c2.scl)),
        (tr("pin.servo"), str(pins.servo_pwm)),
        (tr("pin.limits"), tr("pin.limits_values", top=pins.limit_top, bottom=pins.limit_bottom)),
    ]


def preview_model(settings: Settings) -> Optional[tuple[ArmModel, object]]:
    """The model and a pose to draw for ``settings``: the rest pose, else any reachable square; None when nothing is reachable."""
    model = ArmModel.from_settings(settings)
    try:
        return model, model.rest_pose()
    except ManualMoveError:
        pass
    for x, y in model.geometry.all_square_centers().values():
        try:
            return model, model.pose_at(x, y, 0.0, False, "rest", "")
        except ManualMoveError:
            continue
    return None


class DimensionTab(QWidget):
    def __init__(
        self,
        settings: Settings,
        editor: ArmDimensionEditor,
        on_apply: ApplyHandler,
        can_apply: Callable[[], bool],
        *,
        confirmer: Optional[Confirmer] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._editor = editor
        self._on_apply = on_apply
        self._can_apply = can_apply
        self._confirm = confirmer if confirmer is not None else self._confirm_dialog
        self._applied: dict[str, float] = values_of(settings)
        self._applied_settings = settings
        self._draft_settings: Optional[Settings] = settings
        self._draft_error = ""
        self._saved_message: Optional[tuple[str, str]] = None  # what the last save said, shown until the values change
        self._file_values: Optional[dict[str, float]] = None  # what settings.yaml holds (read once, again after a save or reload)
        self.last_report: Optional[ReachReport] = None

        self.spins: dict[str, QAbstractSpinBox] = {}
        for field in FIELDS:
            spin: QAbstractSpinBox
            if field.integer:
                spin = QSpinBox()
                spin.setRange(int(field.minimum), int(field.maximum))
                spin.setSingleStep(int(field.step))
            else:
                spin = QDoubleSpinBox()
                spin.setRange(field.minimum, field.maximum)
                spin.setSingleStep(field.step)
                spin.setDecimals(field.decimals)
            spin.setKeyboardTracking(False)
            self.spins[field.key] = spin
        self.squares_label = QLabel(str(settings.geometry.squares_per_side))
        self.pulses_label = QLabel()
        self.pulses_label.setStyleSheet(f"color: {theme.TEXT_MUTED};")
        self.hint_label = QLabel(tr("dim.default_hint", path=str(editor.settings_path)))
        self.hint_label.setWordWrap(True)
        self.hint_label.setStyleSheet(f"color: {theme.TEXT_MUTED};")
        self.apply_button = QPushButton(tr("dim.button.apply"))
        self.save_button = QPushButton(tr("dim.button.save"))
        self.revert_button = QPushButton(tr("dim.button.revert"))
        self.reload_button = QPushButton(tr("dim.button.reload"))
        self.state_label = QLabel()
        self.state_label.setWordWrap(True)
        self.report_label = QLabel()
        self.report_label.setWordWrap(True)
        self.report_label.setTextFormat(Qt.TextFormat.RichText)
        self.legend_label = QLabel(tr("dim.report.legend"))
        self.legend_label.setWordWrap(True)
        self.legend_label.setStyleSheet(f"color: {theme.TEXT_MUTED};")

        first = preview_model(settings)
        assert first is not None, "the loaded settings must reach the rest point (the motion planner checked it)"
        model, pose = first
        self.preview = ArmView(model.kinematics, model.geometry, settings.gui, pose, model.bin_point)  # type: ignore[arg-type]

        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.setInterval(PREVIEW_DELAY_MS)
        self._timer.timeout.connect(self.refresh_preview)

        left = QVBoxLayout()
        for group in GROUPS:
            left.addWidget(self._field_group(group))
        left.addWidget(self.hint_label)
        buttons = QHBoxLayout()
        for button in (self.apply_button, self.save_button):
            buttons.addWidget(button)
        left.addLayout(buttons)
        buttons2 = QHBoxLayout()
        for button in (self.revert_button, self.reload_button):
            buttons2.addWidget(button)
        left.addLayout(buttons2)
        left.addWidget(self.state_label)
        left.addStretch(1)
        left_widget = QWidget()
        left_widget.setLayout(left)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(left_widget)
        scroll.setMinimumWidth(settings.gui.panel.width_px + 40)

        right = QVBoxLayout()
        report_box = QGroupBox(tr("dim.group.report"))
        report_layout = QVBoxLayout(report_box)
        report_layout.addWidget(self.report_label)
        report_layout.addWidget(self.legend_label)
        right.addWidget(report_box)
        right.addWidget(self._pins_group(settings))
        right.addStretch(1)
        right_widget = QWidget()
        right_widget.setLayout(right)
        right_widget.setFixedWidth(settings.gui.panel.width_px)

        layout = QHBoxLayout(self)
        layout.addWidget(scroll)
        layout.addWidget(self.preview, 1)
        layout.addWidget(right_widget)

        self._set_spins(self._applied)
        for spin in self.spins.values():
            spin.valueChanged.connect(self._on_value_changed)  # type: ignore[attr-defined]
        self.apply_button.clicked.connect(self.apply)
        self.save_button.clicked.connect(self.save)
        self.revert_button.clicked.connect(self.revert)
        self.reload_button.clicked.connect(self.reload)
        self.refresh_preview()

    # ------------------------------------------------------------------ #
    # Layout
    # ------------------------------------------------------------------ #

    def _field_group(self, group: str) -> QGroupBox:
        box = QGroupBox(tr(f"dim.group.{group}"))
        form = QFormLayout(box)
        for field in FIELDS:
            if field.group == group:
                form.addRow(QLabel(tr(field.label_id)), self.spins[field.key])
        if group == "board":
            form.addRow(QLabel(tr("dim.squares")), self.squares_label)
        if group == "drive":
            form.addRow(self.pulses_label)
        return box

    def _pins_group(self, settings: Settings) -> QGroupBox:
        box = QGroupBox(tr("dim.group.pins"))
        form = QFormLayout(box)
        self.pin_labels: list[QLabel] = []
        for name, value in pin_lines(settings):
            label = QLabel(value)
            label.setStyleSheet("font-family: monospace;")
            self.pin_labels.append(label)
            form.addRow(QLabel(name), label)
        note = QLabel(tr("pin.note"))
        note.setWordWrap(True)
        note.setStyleSheet(f"color: {theme.TEXT_MUTED};")
        form.addRow(note)
        return box

    # ------------------------------------------------------------------ #
    # The draft
    # ------------------------------------------------------------------ #

    def values(self) -> dict[str, float]:
        return {key: spin.value() for key, spin in self.spins.items()}  # type: ignore[attr-defined]

    def _set_spins(self, values: dict[str, float]) -> None:
        for key, value in values.items():
            spin = self.spins[key]
            spin.blockSignals(True)
            spin.setValue(int(value) if isinstance(spin, QSpinBox) else float(value))
            spin.blockSignals(False)
        self._mark_changed()

    def _changed_keys(self) -> list[str]:
        values = self.values()
        return [key for key, value in values.items() if abs(value - self._applied[key]) > 1e-9]

    def _mark_changed(self) -> None:
        changed = set(self._changed_keys())
        for key, spin in self.spins.items():
            spin.setStyleSheet(CHANGED_STYLE if key in changed else "")

    def _on_value_changed(self, *_args: object) -> None:
        self._mark_changed()
        self._timer.start()

    @property
    def draft_settings(self) -> Optional[Settings]:
        return self._draft_settings

    def refresh_preview(self) -> None:
        """Check the draft with the loader and the reach check, and redraw the preview."""
        self._timer.stop()
        values = self.values()
        self._update_pulses(values)
        try:
            draft = self._editor.preview(values)
        except (ConfigError, ValueError, KeyError) as exc:
            self._draft_settings, self._draft_error = None, str(exc)
            self.report_label.setText("")
            self.preview.set_marks({})
            self._update_controls()
            return
        self._draft_settings, self._draft_error = draft, ""
        report = check_reach(draft)
        self.last_report = report
        self.report_label.setText(
            "<br>".join(f'<span style="color:{color}">{html.escape(text)}</span>' for text, color in report_lines(report))
        )
        shown = preview_model(draft)
        if shown is not None:
            model, pose = shown
            self.preview.set_model(model.kinematics, model.geometry, pose, model.bin_point)  # type: ignore[arg-type]
        self.preview.set_marks({p.name: MARK_COLORS[p.status] for p in report.problems if p.name not in (REST_NAME, BIN_NAME)})
        self._update_controls()

    def _update_pulses(self, values: dict[str, float]) -> None:
        pulses = values["drive.full_steps_per_rev"] * values["drive.microstepping"] * values["drive.gear_ratio"]
        resolution = 360.0 / pulses if pulses > 0 else float("nan")
        self.pulses_label.setText(tr("dim.pulses", pulses=f"{pulses:g}", resolution=f"{resolution:.4f}"))

    # ------------------------------------------------------------------ #
    # Buttons
    # ------------------------------------------------------------------ #

    def refresh_controls(self) -> None:
        self._update_controls()

    def _draft_playable(self) -> bool:
        """The loader accepted the draft and the arm reaches every square, the rest point and the bin (the motion planner and the
        program start refuse anything less, so such a draft is never applied nor saved)."""
        report = self.last_report
        return self._draft_settings is not None and report is not None and not report.unreachable

    def _update_controls(self) -> None:
        allowed = self._can_apply()
        playable = self._draft_playable()
        changed = bool(self._changed_keys())
        self.apply_button.setEnabled(allowed and playable and changed)
        self.save_button.setEnabled(allowed and playable)
        self.revert_button.setEnabled(changed)
        if changed:
            self._saved_message = None
        if self._draft_error:
            self._set_state(tr("dim.state.refused", error=self._draft_error), theme.STATUS_ERROR)
        elif not playable:
            self._set_state(tr("dim.state.unplayable"), theme.STATUS_ERROR)
        elif not allowed and changed:
            self._set_state(tr("dim.state.locked"), theme.STATUS_WARN)
        elif changed:
            self._set_state(tr("dim.state.draft"), theme.STATUS_WARN)
        elif self._file_differs():
            self._set_state(tr("dim.state.applied"), theme.STATUS_WARN)
        elif self._saved_message is not None:
            self._set_state(*self._saved_message)
        else:
            self._set_state(tr("dim.state.same"), theme.TEXT_MUTED)

    def _file_differs(self) -> bool:
        if self._file_values is None:
            try:
                self._file_values = self._editor.file_values()
            except (ConfigError, ValueError):
                return True
        on_disk = self._file_values
        return any(abs(on_disk[key] - self._applied[key]) > 1e-9 for key in on_disk)

    def _set_state(self, text: str, color: str) -> None:
        self.state_label.setText(text)
        self.state_label.setStyleSheet(f"color: {color};")

    def apply(self) -> bool:
        """Use the draft in the simulation (the board view, the chess motion, the manual control). Not written to disk."""
        if self._timer.isActive():
            self.refresh_preview()
        draft = self._draft_settings
        if draft is None or not self._can_apply() or not self._draft_playable():
            self._update_controls()
            return False
        error = self._on_apply(draft, False)
        if error:
            self._set_state(tr("dim.state.refused", error=error), theme.STATUS_ERROR)
            return False
        self._applied, self._applied_settings = self.values(), draft
        self._mark_changed()
        self._update_controls()
        return True

    def save(self) -> bool:
        """Write the draft into settings.yaml (after a question), then use it."""
        if self._timer.isActive():
            self.refresh_preview()
        if not self._can_apply() or not self._draft_playable():
            self._update_controls()
            return False
        if not self._confirm("dim.confirm.save"):
            return False
        try:
            result = self._editor.save(self.values())
        except (ConfigError, ValueError, KeyError, OSError) as exc:
            self._set_state(tr("dim.state.refused", error=str(exc)), theme.STATUS_ERROR)
            return False
        error = self._on_apply(result.settings, True)
        if error:
            self._set_state(tr("dim.state.refused", error=error), theme.STATUS_ERROR)
            return False
        self._applied, self._applied_settings = self.values(), result.settings
        self._file_values = values_of(result.settings)
        if result.generate_error:
            self._saved_message = (tr("dim.state.generate_error", error=result.generate_error), theme.STATUS_ERROR)
        elif result.firmware_changed:
            self._saved_message = (tr("dim.state.saved_firmware", keys=", ".join(result.firmware_changed)), theme.STATUS_WARN)
        else:
            self._saved_message = (tr("dim.state.saved", path=str(self._editor.settings_path)), theme.STATUS_OK)
        self._mark_changed()
        self._update_controls()
        logger.info("arm dimensions saved: %s", ", ".join(result.changed) or "nothing changed")
        return True

    def revert(self) -> None:
        """Back to the values in use."""
        self._set_spins(self._applied)
        self.refresh_preview()

    def reload(self) -> None:
        """Put the values settings.yaml holds now into the boxes (as a draft: Apply uses them)."""
        try:
            values = self._editor.file_values()
        except (ConfigError, ValueError) as exc:
            self._set_state(tr("dim.state.refused", error=str(exc)), theme.STATUS_ERROR)
            return
        self._file_values = dict(values)
        self._set_spins(values)
        self.refresh_preview()

    def _confirm_dialog(self, string_id: str) -> bool:
        answer = QMessageBox.question(self, tr("app.title"), tr(string_id))
        return answer == QMessageBox.StandardButton.Yes

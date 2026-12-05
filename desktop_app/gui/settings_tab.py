"""The Settings tab: edit config/settings.yaml while the program runs.

Layout: a header (title, what the tab does, the firmware check), a tool row (search, "only values not yet confirmed", a count),
then a section list on the left and the rows of the chosen group on the right, and the message and the buttons at the bottom.

The keys come in three groups, each a page with one table:

* important keys: ``commander.*``, ``link.*`` (mostly null until decided) and the serial port of this machine;
* hardware: the geometry (l, m, n, k, square, border...), the grasp angles and the capture / reserve / park layout;
* firmware keys: soft-locked. They are generated into the firmware headers, so a new value only matters after
  ``python -m tools.gen_all`` and a flash; the group opens only when the operator asks for it.

The section list shows each group with the sections inside it (``commander``, ``electrical.z_axis``, ...): a group shows all its
rows, a section only its own. The search matches the key and its comment.

Every row is one key: its name (in the "not confirmed" colour while it is listed under ``assumed:``), a text field holding the
value as the file writes it (``null``, ``12.5``, ``[1, 2]``), its unit, a "confirmed" box (a confirmed key leaves the ``assumed:``
list) and the comment of settings.yaml. Nothing is written until "Save": the draft is checked with the same loader the program
starts with, then the file is saved (comments kept, a ``.bak`` beside it), the generated files are made again and the owner of
the robot is asked (``SettingsChanged``) to take the new values into use; it answers ``SettingsApplied``.

All file work is in ``utils/settings_editor.py``; this widget only shows it and publishes the request.
"""

from __future__ import annotations

import logging
from typing import Callable, Optional

from PySide6.QtCore import Qt
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QAbstractItemView,
    QCheckBox,
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QStackedWidget,
    QTableWidget,
    QTableWidgetItem,
    QTreeWidget,
    QTreeWidgetItem,
    QVBoxLayout,
    QWidget,
)

from desktop_app.core.ui_requests import FirmwareChecked, SettingsApplied, SettingsChanged
from desktop_app.gui.bridge import GuiBridge
from desktop_app.gui.button_policy import settings_editable
from desktop_app.gui.strings_vi import STRINGS, tr
from desktop_app.utils import theme
from desktop_app.utils.settings import ConfigError, Settings
from desktop_app.utils.settings_editor import GROUP_FIRMWARE, GROUPS, EditError, SettingEntry, SettingsFiles

logger = logging.getLogger(__name__)

COLUMNS = ("key", "value", "unit", "confirmed", "description")
KEY_COLUMN, VALUE_COLUMN, UNIT_COLUMN, CONFIRMED_COLUMN, DESCRIPTION_COLUMN = range(len(COLUMNS))
Confirmer = Callable[[str, str], bool]  # (string id, extra text) -> yes or no
NavTarget = tuple[str, Optional[str]]  # (group, section or None for the whole group)


def section_of(key: str) -> str:
    """The section a key is listed under: its first part, or the first two for the many ``electrical.*`` keys."""
    parts = key.split(".")
    if parts[0] == "electrical" and len(parts) > 2:
        return ".".join(parts[:2])
    return parts[0]


def section_title(section: str) -> str:
    """The Vietnamese name of a section, or the section itself when there is none."""
    string_id = f"cfg.section.{section}"
    return tr(string_id) if string_id in STRINGS else section


class SettingsTab(QWidget):
    def __init__(
        self,
        bridge: GuiBridge,
        settings: Settings,
        *,
        files: Optional[SettingsFiles] = None,
        confirmer: Optional[Confirmer] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._bridge = bridge
        self.settings = settings  # what is saved and (once the owner answered) in use
        self._layout_cfg = settings.gui.settings_tab
        self._files = files if files is not None else SettingsFiles()
        self._confirm = confirmer if confirmer is not None else self._confirm_dialog
        self._entries: dict[str, SettingEntry] = {}
        self._row_keys: dict[str, list[str]] = {}
        self._nav_target: NavTarget = (GROUPS[0], None)
        self.editors: dict[str, QLineEdit] = {}
        self.confirm_boxes: dict[str, QCheckBox] = {}
        self.tables: dict[str, QTableWidget] = {}
        self._group_items: dict[str, QTreeWidgetItem] = {}

        self.firmware_label = QLabel(tr("cfg.firmware.unknown"))
        self.firmware_label.setObjectName(theme.CHIP_OBJECT_NAME)
        self.firmware_label.setWordWrap(True)
        self.unlock_box = QCheckBox(tr("cfg.unlock_firmware"))
        self.search_edit = QLineEdit()
        self.search_edit.setPlaceholderText(tr("cfg.search"))
        self.search_edit.setClearButtonEnabled(True)
        self.only_assumed_box = QCheckBox(tr("cfg.only_assumed"))
        self.summary_label = QLabel()
        self.summary_label.setObjectName(theme.MUTED_OBJECT_NAME)
        self.nav = QTreeWidget()
        self.nav.setHeaderHidden(True)
        self.nav.setFixedWidth(self._layout_cfg.nav_width_px)
        self.nav.setRootIsDecorated(False)
        self.pages = QStackedWidget()
        self.check_button = QPushButton(tr("cfg.button.check"))
        self.revert_button = QPushButton(tr("cfg.button.revert"))
        self.save_button = QPushButton(tr("cfg.button.save"))
        self.save_button.setObjectName(theme.PRIMARY_OBJECT_NAME)
        self.message_label = QLabel()
        self.message_label.setWordWrap(True)

        for group in GROUPS:
            self.pages.addWidget(self._group_page(group))

        outer = QVBoxLayout(self)
        outer.addLayout(self._header())
        outer.addLayout(self._tool_row())
        body = QHBoxLayout()
        body.addWidget(self.nav)
        body.addWidget(self.pages, 1)
        outer.addLayout(body, 1)
        outer.addLayout(self._footer())

        self.load_rows()
        self.nav.itemSelectionChanged.connect(self._on_nav_changed)
        self.search_edit.textChanged.connect(lambda _text: self._apply_filter())
        self.only_assumed_box.toggled.connect(lambda _on: self._apply_filter())
        self.unlock_box.clicked.connect(self._on_unlock_clicked)
        self.check_button.clicked.connect(self.check)
        self.revert_button.clicked.connect(self.revert)
        self.save_button.clicked.connect(self.save)
        bridge.firmwareChecked.connect(self._on_firmware_checked)
        bridge.settingsApplied.connect(self._on_applied)
        bridge.stateChanged.connect(lambda _event: self._update_enabled())
        self._update_enabled()

    # ------------------------------------------------------------------ #
    # Layout
    # ------------------------------------------------------------------ #

    def _header(self) -> QHBoxLayout:
        title = QLabel(tr("cfg.title"))
        title.setObjectName(theme.HEADING_OBJECT_NAME)
        intro = QLabel(tr("cfg.intro"))
        intro.setObjectName(theme.MUTED_OBJECT_NAME)
        intro.setWordWrap(True)
        text = QVBoxLayout()
        text.addWidget(title)
        text.addWidget(intro)
        row = QHBoxLayout()
        row.addLayout(text, 1)
        row.addWidget(self.firmware_label, 0, Qt.AlignmentFlag.AlignTop)
        return row

    def _tool_row(self) -> QHBoxLayout:
        legend = QLabel(tr("cfg.legend"))
        legend.setObjectName(theme.MUTED_OBJECT_NAME)
        row = QHBoxLayout()
        row.addWidget(self.search_edit, 1)
        row.addWidget(self.only_assumed_box)
        row.addWidget(legend)
        row.addWidget(self.summary_label)
        return row

    def _footer(self) -> QHBoxLayout:
        row = QHBoxLayout()
        row.addWidget(self.message_label, 1)
        row.addWidget(self.revert_button)
        row.addWidget(self.check_button)
        row.addWidget(self.save_button)
        return row

    def _group_page(self, group: str) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        title = QLabel(tr(f"cfg.group.{group}"))
        title.setObjectName(theme.HEADING_OBJECT_NAME)
        description = QLabel(tr(f"cfg.group_desc.{group}"))
        description.setObjectName(theme.MUTED_OBJECT_NAME)
        description.setWordWrap(True)
        layout.addWidget(title)
        layout.addWidget(description)
        if group == GROUP_FIRMWARE:
            banner = QFrame()
            banner.setObjectName(theme.BANNER_OBJECT_NAME)
            banner_layout = QVBoxLayout(banner)
            note = QLabel(tr("cfg.firmware_note"))
            note.setWordWrap(True)
            banner_layout.addWidget(note)
            banner_layout.addWidget(self.unlock_box)
            layout.addWidget(banner)
        table = QTableWidget(0, len(COLUMNS))
        table.setHorizontalHeaderLabels([tr(f"cfg.column.{name}") for name in COLUMNS])
        table.horizontalHeaderItem(CONFIRMED_COLUMN).setToolTip(tr("cfg.column.confirmed_tip"))
        table.verticalHeader().setVisible(False)
        table.setSelectionMode(QAbstractItemView.SelectionMode.NoSelection)
        table.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        table.setAlternatingRowColors(True)
        table.setShowGrid(False)
        table.setWordWrap(False)
        table.setTextElideMode(Qt.TextElideMode.ElideRight)
        header = table.horizontalHeader()
        header.setDefaultAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        header.setSectionResizeMode(KEY_COLUMN, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(VALUE_COLUMN, QHeaderView.ResizeMode.Fixed)
        header.resizeSection(VALUE_COLUMN, self._layout_cfg.value_width_px)
        header.setSectionResizeMode(UNIT_COLUMN, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(CONFIRMED_COLUMN, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(DESCRIPTION_COLUMN, QHeaderView.ResizeMode.Stretch)
        self.tables[group] = table
        layout.addWidget(table, 1)
        return page

    # ------------------------------------------------------------------ #
    # Building the rows
    # ------------------------------------------------------------------ #

    def load_rows(self) -> None:
        """(Re)read the files and show every row with the saved value; drafts are dropped."""
        self._entries = {entry.key: entry for entry in self._files.entries()}
        self.editors.clear()
        self.confirm_boxes.clear()
        for group, table in self.tables.items():
            table.setRowCount(0)
            keys = [e.key for e in self._entries.values() if e.group == group]
            keys.sort(key=lambda k: (section_of(k), k))  # rows of one section stay together
            self._row_keys[group] = keys
            for key in keys:
                self._add_row(table, self._entries[key])
            table.resizeRowsToContents()
        self._lock_firmware(True)
        self._build_nav()
        self._apply_filter()

    def _add_row(self, table: QTableWidget, entry: SettingEntry) -> None:
        row = table.rowCount()
        table.insertRow(row)
        tip = entry.comment
        if entry.local:
            tip = f"{tip}\n{tr('cfg.local_hint')}"
        if entry.value is None:
            tip = f"{tip}\n{tr('cfg.null_hint')}"
        key_item = QTableWidgetItem(entry.key)
        key_item.setToolTip(tip)
        key_item.setFlags(Qt.ItemFlag.ItemIsEnabled)
        if entry.assumed:
            key_item.setForeground(QColor(theme.CFG_ASSUMED))
        table.setItem(row, KEY_COLUMN, key_item)

        editor = QLineEdit(entry.text)
        editor.setObjectName(theme.CELL_EDITOR_OBJECT_NAME)
        editor.setToolTip(tip)
        editor.textChanged.connect(lambda _text, key=entry.key: self._mark(key))
        table.setCellWidget(row, VALUE_COLUMN, editor)
        self.editors[entry.key] = editor

        unit_item = QTableWidgetItem(entry.unit)
        unit_item.setFlags(Qt.ItemFlag.ItemIsEnabled)
        unit_item.setForeground(QColor(theme.TEXT_MUTED))
        table.setItem(row, UNIT_COLUMN, unit_item)

        box = QCheckBox()
        box.setChecked(not entry.assumed)
        box.setEnabled(entry.assumed and not entry.local)  # a confirmed key is not made assumed again here
        box.setToolTip(tr("cfg.column.confirmed_tip"))
        box.toggled.connect(lambda _on: self._update_summary())
        holder = QWidget()
        holder_layout = QHBoxLayout(holder)
        holder_layout.setContentsMargins(0, 0, 0, 0)
        holder_layout.addWidget(box, 0, Qt.AlignmentFlag.AlignCenter)
        table.setCellWidget(row, CONFIRMED_COLUMN, holder)
        self.confirm_boxes[entry.key] = box

        description = QTableWidgetItem(entry.comment.replace("\n", " "))
        description.setToolTip(tip)
        description.setFlags(Qt.ItemFlag.ItemIsEnabled)
        description.setForeground(QColor(theme.TEXT_MUTED))
        table.setItem(row, DESCRIPTION_COLUMN, description)

    def _mark(self, key: str) -> None:
        """Outline a draft that differs from the saved value."""
        dirty = self.editors[key].text().strip() != self._entries[key].text
        self.editors[key].setStyleSheet(f"border: 1px solid {theme.CFG_DIRTY};" if dirty else "")
        self._update_summary()

    # ------------------------------------------------------------------ #
    # Section list, search and filter
    # ------------------------------------------------------------------ #

    def _build_nav(self) -> None:
        self.nav.blockSignals(True)
        self.nav.clear()
        self._group_items.clear()
        for group in GROUPS:
            group_item = QTreeWidgetItem([tr(f"cfg.nav.{group}")])
            group_item.setData(0, Qt.ItemDataRole.UserRole, (group, None))
            font = group_item.font(0)
            font.setBold(True)
            group_item.setFont(0, font)
            self.nav.addTopLevelItem(group_item)
            self._group_items[group] = group_item
            sections: list[str] = []
            for key in self._row_keys.get(group, []):
                if section_of(key) not in sections:
                    sections.append(section_of(key))
            for section in sections:
                child = QTreeWidgetItem([section_title(section)])
                child.setData(0, Qt.ItemDataRole.UserRole, (group, section))
                child.setToolTip(0, section)
                group_item.addChild(child)
        self.nav.expandAll()
        self.nav.blockSignals(False)
        self._select_nav(self._nav_target)

    def _select_nav(self, target: NavTarget) -> None:
        for index in range(self.nav.topLevelItemCount()):
            group_item = self.nav.topLevelItem(index)
            for item in (group_item, *(group_item.child(i) for i in range(group_item.childCount()))):
                if item.data(0, Qt.ItemDataRole.UserRole) == target:
                    self.nav.setCurrentItem(item)
                    self._show(target)
                    return
        first = self.nav.topLevelItem(0)
        if first is not None:
            self.nav.setCurrentItem(first)
            self._show(first.data(0, Qt.ItemDataRole.UserRole))

    def _on_nav_changed(self) -> None:
        item = self.nav.currentItem()
        if item is not None:
            self._show(item.data(0, Qt.ItemDataRole.UserRole))

    def _show(self, target: NavTarget) -> None:
        self._nav_target = (target[0], target[1])
        self.pages.setCurrentIndex(GROUPS.index(target[0]))
        self._apply_filter()

    def show_group(self, group: str, section: Optional[str] = None) -> None:
        """Open a group (or one section of it) as if it was clicked in the section list."""
        self._select_nav((group, section))

    def _row_visible(self, group: str, key: str) -> bool:
        entry = self._entries[key]
        nav_group, nav_section = self._nav_target
        if group == nav_group and nav_section is not None and section_of(key) != nav_section:
            return False
        if self.only_assumed_box.isChecked() and not entry.assumed:
            return False
        needle = self.search_edit.text().strip().casefold()
        return not needle or needle in key.casefold() or needle in entry.comment.casefold()

    def _apply_filter(self) -> None:
        for group, table in self.tables.items():
            shown = 0
            for row, key in enumerate(self._row_keys.get(group, [])):
                visible = self._row_visible(group, key)
                table.setRowHidden(row, not visible)
                shown += visible
            item = self._group_items.get(group)
            if item is not None:
                item.setText(0, tr("cfg.nav.count", name=tr(f"cfg.nav.{group}"), count=shown))
        self._update_summary()

    def _update_summary(self) -> None:
        assumed = sum(1 for e in self._entries.values() if e.assumed)
        dirty = len(self.draft()) + len(self.confirmed_draft()) if self.editors else 0
        self.summary_label.setText(tr("cfg.summary", total=len(self._entries), assumed=assumed, dirty=dirty))

    # ------------------------------------------------------------------ #
    # The firmware lock
    # ------------------------------------------------------------------ #

    def firmware_locked(self) -> bool:
        return not self.unlock_box.isChecked()

    def _lock_firmware(self, locked: bool) -> None:
        self.unlock_box.setChecked(not locked)
        for key, entry in self._entries.items():
            if entry.group == GROUP_FIRMWARE:
                self.editors[key].setReadOnly(locked)
                self.confirm_boxes[key].setEnabled(entry.assumed and not locked)

    def _on_unlock_clicked(self, checked: bool) -> None:
        if checked and not self._confirm("cfg.confirm_unlock", ""):
            self._lock_firmware(True)
            return
        self._lock_firmware(not checked)

    # ------------------------------------------------------------------ #
    # Drafts
    # ------------------------------------------------------------------ #

    def draft(self) -> dict[str, str]:
        """The rows whose text differs from the saved value: key -> literal."""
        return {k: e.text().strip() for k, e in self.editors.items() if e.text().strip() != self._entries[k].text}

    def confirmed_draft(self) -> list[str]:
        """Rows the operator ticked as confirmed on the hardware (they leave the ``assumed:`` list)."""
        return [k for k, box in self.confirm_boxes.items() if box.isEnabled() and box.isChecked() and self._entries[k].assumed]

    def revert(self) -> None:
        self.load_rows()
        self.message_label.setText("")

    def check(self) -> bool:
        """Validate the draft without writing anything."""
        edits = self.draft()
        confirmed = self.confirmed_draft()
        if not edits and not confirmed:
            self.message_label.setText(tr("cfg.nothing"))
            return False
        try:
            self._files.preview(edits, confirmed)
        except (EditError, ConfigError) as exc:
            self.message_label.setText(tr("cfg.refused", detail=str(exc)))
            return False
        self.message_label.setText(tr("cfg.valid", count=len(edits) + len(confirmed)))
        return True

    def save(self) -> bool:
        """Check, write, regenerate and hand the new settings to the owner of the robot. False: nothing was written."""
        if not settings_editable(self._bridge.state):
            self.message_label.setText(tr("cfg.not_idle"))
            return False
        edits, confirmed = self.draft(), self.confirmed_draft()
        if not edits and not confirmed:
            self.message_label.setText(tr("cfg.nothing"))
            return False
        firmware_edited = any(self._entries[k].group == GROUP_FIRMWARE for k in edits)
        if firmware_edited and "firmware.version" not in edits and not self._confirm("cfg.confirm_version_not_bumped", ""):
            return False
        try:
            result = self._files.save(edits, confirmed)
        except (EditError, ConfigError, OSError) as exc:
            self.message_label.setText(tr("cfg.refused", detail=str(exc)))
            return False
        self.settings = result.settings
        lines = [tr("cfg.saved", count=len(result.changed) + len(confirmed))]
        if result.generate_error:
            lines.append(tr("cfg.generate_failed", detail=result.generate_error))
        elif result.generated:
            lines.append(tr("cfg.generated", files=", ".join(result.generated)))
        if result.firmware_changed:
            lines.append(tr("cfg.firmware_reflash", keys=", ".join(result.firmware_changed)))
        lines.append(tr("cfg.apply_waiting"))
        self.message_label.setText("\n".join(lines))
        self._bridge.publish(SettingsChanged(result.settings))
        self.load_rows()
        return True

    # ------------------------------------------------------------------ #
    # From the bus
    # ------------------------------------------------------------------ #

    def _on_applied(self, event: SettingsApplied) -> None:
        base = self.message_label.text().replace(tr("cfg.apply_waiting"), "").rstrip("\n")
        verdict = tr("cfg.applied") if event.ok else tr("cfg.apply_refused", detail=event.detail)
        self.message_label.setText(f"{base}\n{verdict}" if base else verdict)

    def _on_firmware_checked(self, event: FirmwareChecked) -> None:
        values = dict(
            firmware=event.firmware,
            protocol=event.protocol,
            expected_firmware=event.expected_firmware,
            expected_protocol=event.expected_protocol,
        )
        self.firmware_label.setText(tr("cfg.firmware.ok" if event.ok else "cfg.firmware.mismatch", **values))

    def _update_enabled(self) -> None:
        editable = settings_editable(self._bridge.state)
        self.save_button.setEnabled(editable)
        self.save_button.setToolTip("" if editable else tr("cfg.not_idle"))

    def _confirm_dialog(self, string_id: str, _extra: str) -> bool:
        return QMessageBox.question(self, tr("app.title"), tr(string_id)) == QMessageBox.StandardButton.Yes

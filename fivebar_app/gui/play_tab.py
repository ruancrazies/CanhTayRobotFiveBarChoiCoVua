"""The Play tab: virtual board on the left, the five-bar arm view in the middle, the control panel on the right.

The tab never decides what is allowed: it mirrors the FSM state into the enabled controls (``button_policy``) and turns a click
into a request; the FSM may refuse. The human move is entered by clicking the board and pressing Confirm (no camera).
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Callable, Optional

import chess
from PySide6.QtWidgets import QFileDialog, QHBoxLayout, QLabel, QMessageBox, QVBoxLayout, QWidget

from desktop_app.core.fsm import BOARD_BEFORE, FsmStatus, RequestRejected, State, StateChanged, Trigger
from desktop_app.core.game_state import GameState, MoveRecord
from desktop_app.core.ui_requests import PromotionChoiceAsked, PromotionChoiceRequest, SetModeRequest
from desktop_app.gui.board_widget import BoardWidget
from desktop_app.gui.button_policy import ControlFlags, controls_for
from desktop_app.gui.move_entry import MoveEntry
from desktop_app.gui.piece_glyphs import captured_text
from desktop_app.utils import theme
from desktop_app.utils.settings import Settings
from fivebar_app.arm_motion import ArmMotionPlanner
from fivebar_app.gui.arm_view import ArmView
from fivebar_app.gui.bridge import FiveBarBridge
from fivebar_app.gui.control_panel import FiveBarControlPanel
from fivebar_app.gui.strings import tr

logger = logging.getLogger(__name__)

GameProvider = Callable[[], Optional[GameState]]
PromotionChooser = Callable[[], Optional[int]]
Asker = Callable[[str], bool]
PROMOTION_PIECES = (chess.QUEEN, chess.ROOK, chess.BISHOP, chess.KNIGHT)


def move_lines(history: tuple[MoveRecord, ...]) -> list[str]:
    """``['1. e4 e5', '2. Nf3']``: one line per full move, from the committed history."""
    lines: list[str] = []
    for record in history:
        if record.color == chess.WHITE or not lines:
            prefix = f"{len(lines) + 1}. " if record.color == chess.WHITE else f"{len(lines) + 1}... "
            lines.append(prefix + record.san)
        else:
            lines[-1] += " " + record.san
    return lines


def captured_by_color(history: tuple[MoveRecord, ...]) -> dict[chess.Color, list[chess.PieceType]]:
    """The pieces each colour has LOST, from the history."""
    lost: dict[chess.Color, list[chess.PieceType]] = {chess.WHITE: [], chess.BLACK: []}
    for record in history:
        if record.captured is not None:
            lost[not record.color].append(record.captured)
    return lost


class FiveBarPlayTab(QWidget):
    def __init__(
        self,
        bridge: FiveBarBridge,
        settings: Settings,
        game_provider: GameProvider,
        planner: ArmMotionPlanner,
        *,
        promotion_chooser: Optional[PromotionChooser] = None,
        asker: Optional[Asker] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._bridge = bridge
        self._game_provider = game_provider
        self._choose_promotion = promotion_chooser if promotion_chooser is not None else self._promotion_dialog
        self._ask = asker if asker is not None else self._question_dialog
        self._entry = MoveEntry()

        self.board = BoardWidget(settings.gui, settings.geometry.squares_per_side)
        self.arm_view = ArmView(planner.kinematics, planner.geometry, settings.gui, planner.rest_pose(), planner.bin_point)
        self.panel = FiveBarControlPanel(settings.gui)
        layout = QHBoxLayout(self)
        self.simulation_note = QLabel(tr("esp32.simulation_note"))
        self.simulation_note.setWordWrap(True)
        self.simulation_note.setStyleSheet(f"color: {theme.TEXT_MUTED};")
        middle = QVBoxLayout()
        middle.addWidget(self.arm_view, 1)
        middle.addWidget(self.simulation_note)
        layout.addWidget(self.board, 1)
        layout.addLayout(middle, 1)
        layout.addWidget(self.panel)

        bridge.stateChanged.connect(self._on_state_changed)
        bridge.statusChanged.connect(lambda _status: self.refresh_controls())
        bridge.gameUpdated.connect(lambda _event: self.refresh_game())
        bridge.requestRejected.connect(self._on_rejected)
        bridge.promotionChoiceAsked.connect(self._on_promotion_asked)
        bridge.armPose.connect(self.arm_view.set_pose)
        bridge.esp32Status.connect(self.panel.set_esp32)
        self.board.squareClicked.connect(self._on_square_clicked)
        panel = self.panel
        panel.programClicked.connect(self._on_program)
        panel.modeChosen.connect(lambda key: bridge.publish(SetModeRequest(key)))
        panel.startClicked.connect(self._on_start)
        panel.pauseResumeClicked.connect(self._on_pause_resume)
        panel.newGameClicked.connect(lambda: bridge.request(Trigger.NEW_GAME))
        panel.confirmClicked.connect(self._on_confirm)
        panel.resyncClicked.connect(self._on_resync)
        panel.savePgnClicked.connect(self._on_save_pgn)
        self.refresh_game()
        self.refresh_controls()

    def set_planner(self, planner: ArmMotionPlanner) -> None:
        """Other arm dimensions (the "Kích thước cánh tay" tab): redraw the arm view with them."""
        self.arm_view.set_model(planner.kinematics, planner.geometry, planner.rest_pose(), planner.bin_point)
        self.refresh_game()

    # ------------------------------------------------------------------ #
    # Mirroring the FSM and the game
    # ------------------------------------------------------------------ #

    def _flags(self) -> ControlFlags:
        game = self._game_provider()
        return ControlFlags(
            pause_pending=self._bridge.pause_pending,
            homing_required=self._bridge.homing_required,
            pending_move=game is not None and game.pending_move is not None,
            human_move_ready=self._entry.state.move is not None,
            has_moves=game is not None and bool(game.history),
        )

    def refresh_controls(self) -> None:
        self.panel.apply_controls(controls_for(self._bridge.state, self._flags()))

    def refresh_game(self) -> None:
        game = self._game_provider()
        status = self._bridge.status
        human = status.human_color if status is not None and status.human_color is not None else self.panel.human_color
        self.board.set_white_at_bottom(human == chess.WHITE)
        if game is None:
            self.board.show_fen(chess.STARTING_FEN)
            self.arm_view.set_fen(chess.STARTING_FEN)
            self.board.set_last_move(None)
            self.panel.set_moves([])
            self.panel.set_captured("")
            return
        self.board.show_fen(game.fen())
        self.arm_view.set_fen(game.fen())
        history = game.history
        self.board.set_last_move(history[-1].uci if history else None)
        self.panel.set_moves(move_lines(history))
        lost = captured_by_color(history)
        self.panel.set_captured(
            f"{tr('side.white')}: {captured_text(lost[chess.WHITE], chess.WHITE)}\n"
            f"{tr('side.black')}: {captured_text(lost[chess.BLACK], chess.BLACK)}"
        )
        self.refresh_controls()

    def _on_state_changed(self, event: StateChanged) -> None:
        if event.current is not State.WAIT_HUMAN:
            self._clear_entry()
        self.refresh_game()
        self.refresh_controls()

    def _on_rejected(self, event: RequestRejected) -> None:
        logger.info("request %s refused in %s", event.trigger.value, event.state.value)

    # ------------------------------------------------------------------ #
    # Entering the human's move
    # ------------------------------------------------------------------ #

    def _clear_entry(self) -> None:
        self._entry.reset()
        self.board.set_selection(None)

    def _on_square_clicked(self, square: int) -> None:
        game, status = self._game_provider(), self._bridge.status
        if self._bridge.state is not State.WAIT_HUMAN or game is None or status is None or status.human_color is None:
            return
        state = self._entry.click(game.board, square, status.human_color)
        if state.needs_promotion:
            piece = self._choose_promotion()
            state = self._entry.choose_promotion(piece) if piece is not None else self._entry.reset()
        self.board.set_selection(state.selected, state.targets)
        self.refresh_controls()

    def _on_confirm(self) -> None:
        move = self._entry.state.move
        if move is None:
            return
        self._bridge.request(Trigger.HUMAN_MOVE, move=move)
        self._clear_entry()
        self.refresh_controls()

    # ------------------------------------------------------------------ #
    # Buttons
    # ------------------------------------------------------------------ #

    def _on_program(self) -> None:
        """The program switch: IDLE -> INIT (on), anywhere else -> IDLE (off). The FSM may refuse (deferred states)."""
        self._bridge.request(Trigger.YOLO_ON if self._bridge.state is State.IDLE else Trigger.YOLO_OFF)
        self.refresh_controls()

    def _on_start(self) -> None:
        payload: dict[str, object] = {"human_color": self.panel.human_color}
        game = self._game_provider()
        if game is not None and game.pending_move is not None:
            if not self._ask("msg.board_before_move"):
                return
            payload.update(pending="redo", board=BOARD_BEFORE)
        self.board.set_white_at_bottom(self.panel.human_color == chess.WHITE)
        self._bridge.request(Trigger.START, **payload)

    def _on_pause_resume(self) -> None:
        resume = controls_for(self._bridge.state, self._flags()).pause_resume_is_resume
        self._bridge.request(Trigger.RESUME if resume else Trigger.PAUSE)

    def _on_resync(self) -> None:
        payload: dict[str, object] = {}
        if self._bridge.chain_started and not self._bridge.homing_required:
            if not self._ask("msg.board_before_move"):
                return
            payload["board"] = BOARD_BEFORE
        self._bridge.request(Trigger.RESYNC, **payload)

    def _on_save_pgn(self) -> None:
        game = self._game_provider()
        if game is None:
            return
        path, _ = QFileDialog.getSaveFileName(self, tr("button.save_pgn"), "", tr("file.pgn_filter"))
        if path:
            Path(path).write_text(game.pgn(), encoding="utf-8")
            logger.info("PGN saved to %s", path)

    # ------------------------------------------------------------------ #
    # Questions to the operator
    # ------------------------------------------------------------------ #

    def _on_promotion_asked(self, _event: PromotionChoiceAsked) -> None:
        piece = self._choose_promotion()
        if piece is not None:
            self._bridge.publish(PromotionChoiceRequest(piece))

    def _question_dialog(self, string_id: str) -> bool:
        answer = QMessageBox.question(self, tr("app.title"), tr(string_id))
        return answer == QMessageBox.StandardButton.Yes

    def _promotion_dialog(self) -> Optional[int]:
        box = QMessageBox(self)
        box.setWindowTitle(tr("msg.choose_promotion"))
        box.setText(tr("msg.choose_promotion"))
        buttons = {box.addButton(tr(f"piece.{chess.piece_symbol(t).upper()}"), QMessageBox.ButtonRole.AcceptRole): t for t in PROMOTION_PIECES}
        box.addButton(tr("button.cancel"), QMessageBox.ButtonRole.RejectRole)
        box.exec()
        return buttons.get(box.clickedButton())  # type: ignore[call-overload]

"""The Play tab (SPEC 11.1): virtual board on the left, camera view in the middle, control widget on the right.

The tab never decides what is allowed. It mirrors the FSM state announced on the Event Bus into the enabled controls
(``button_policy``) and turns a click into a request (``FsmRequest`` or one of ``ui_requests``); the FSM, or the owner of the
resource, may refuse. The board is drawn from GameState (read through ``game_provider``), never from the camera.

Every committed move is announced over the board (``AnnounceOverlay``): a check, and the end of the game as a win, a loss or a
draw for the human. Behind the demo session (``demo=True``) the tab plays like a chess program: Start switches the system on by
itself, a move clicked on the board is played at once (no Confirm), and Take back undoes the human's last move and the answer.
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Callable, Optional

import chess
from PySide6.QtWidgets import QFileDialog, QHBoxLayout, QMessageBox, QWidget

from desktop_app.core.fsm import BOARD_BEFORE, FsmStatus, RequestRejected, State, StateChanged, Trigger
from desktop_app.core.game_state import GameState, GameUpdated, MoveRecord, take_back_plies
from desktop_app.core.ui_requests import (
    CameraStatus,
    DemoStartRequest,
    DetectorStatus,
    LoadModelRequest,
    ModelLoaded,
    ModelLoadFailed,
    PromotionChoiceAsked,
    PromotionChoiceRequest,
    ResumeOrNewAsked,
    ResumeOrNewRequest,
    SelectCameraRequest,
    SetModeRequest,
    SuspectSquares,
    TakeBackRequest,
    UseFallbackRequest,
)
from desktop_app.gui.announce_overlay import AnnounceKind, AnnounceOverlay
from desktop_app.gui.board_widget import BoardWidget
from desktop_app.gui.bridge import GuiBridge
from desktop_app.gui.button_policy import ControlFlags, controls_for
from desktop_app.gui.camera_directory import CameraDirectory, CameraInfo, QtCameraDirectory, preferred
from desktop_app.gui.camera_view import CameraView, FrameProvider
from desktop_app.gui.control_panel import ControlPanel
from desktop_app.gui.move_entry import MoveEntry
from desktop_app.gui.piece_glyphs import captured_text
from desktop_app.gui.strings_vi import STRINGS, tr
from desktop_app.utils.settings import Settings
from desktop_app.vision.calibration import BoardCalibration

logger = logging.getLogger(__name__)

GameProvider = Callable[[], Optional[GameState]]
PromotionChooser = Callable[[], Optional[int]]  # a python-chess piece type, or None when the operator cancels
Asker = Callable[[str], bool]  # a Vietnamese question (a string id) -> yes or no

MODEL_NAME_FILTER = "*.pt *.onnx"  # the YOLO model files of SPEC 8.2 (Ultralytics weights or ONNX)
PROMOTION_PIECES = (chess.QUEEN, chess.ROOK, chess.BISHOP, chess.KNIGHT)


def move_lines(history: tuple[MoveRecord, ...]) -> list[str]:
    """``['1. e4 e5', '2. Nf3']``: one line per full move, from the committed history (white moved first)."""
    lines: list[str] = []
    for record in history:
        if record.color == chess.WHITE or not lines:
            prefix = f"{len(lines) + 1}. " if record.color == chess.WHITE else f"{len(lines) + 1}... "
            lines.append(prefix + record.san)
        else:
            lines[-1] += " " + record.san
    return lines


def captured_by_color(history: tuple[MoveRecord, ...]) -> dict[chess.Color, list[chess.PieceType]]:
    """The pieces each colour has LOST, from the history (an en passant capture is a pawn)."""
    lost: dict[chess.Color, list[chess.PieceType]] = {chess.WHITE: [], chess.BLACK: []}
    for record in history:
        if record.captured is not None:
            lost[not record.color].append(record.captured)
    return lost


class PlayTab(QWidget):
    """Board, camera view and controls, wired to the bridge."""

    def __init__(
        self,
        bridge: GuiBridge,
        settings: Settings,
        game_provider: GameProvider,
        *,
        frame_provider: Optional[FrameProvider] = None,
        camera_directory: Optional[CameraDirectory] = None,
        promotion_chooser: Optional[PromotionChooser] = None,
        asker: Optional[Asker] = None,
        demo: bool = False,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._demo = demo
        self._bridge = bridge
        self._settings = settings
        self._game_provider = game_provider
        self._directory: CameraDirectory = camera_directory if camera_directory is not None else QtCameraDirectory()
        self._choose_promotion = promotion_chooser if promotion_chooser is not None else self._promotion_dialog
        self._ask = asker if asker is not None else self._question_dialog
        self._entry = MoveEntry()
        self._detector_candidate: Optional[chess.Move] = None

        self.board = BoardWidget(settings.gui, settings.geometry.squares_per_side)
        self.announcer = AnnounceOverlay(settings.gui, self.board)
        self.camera_view = CameraView(settings.gui, frame_provider)
        self.panel = ControlPanel(settings.gui)
        layout = QHBoxLayout(self)
        layout.addWidget(self.board, 1)
        layout.addWidget(self.camera_view, 1)
        layout.addWidget(self.panel)
        if demo:  # no camera in the demo: the board takes its room
            self.camera_view.hide()
            self.panel.set_demo(True)

        self._wire()
        self.refresh_models()
        self.refresh_game()
        self.refresh_controls()

    # ------------------------------------------------------------------ #
    # Wiring
    # ------------------------------------------------------------------ #

    def _wire(self) -> None:
        bridge, panel = self._bridge, self.panel
        bridge.stateChanged.connect(self._on_state_changed)
        bridge.statusChanged.connect(self._on_status)
        bridge.gameUpdated.connect(self._on_game_updated)
        bridge.requestRejected.connect(self._on_rejected)
        bridge.detectorStatus.connect(self._on_detector)
        bridge.suspectSquares.connect(self._on_suspects)
        bridge.cameraStatus.connect(self._on_camera_status)
        bridge.modelLoaded.connect(self._on_model_loaded)
        bridge.modelLoadFailed.connect(self._on_model_failed)
        bridge.resumeOrNewAsked.connect(self._on_resume_or_new)
        bridge.promotionChoiceAsked.connect(self._on_promotion_asked)

        self.board.squareClicked.connect(self._on_square_clicked)
        panel.refreshCamerasClicked.connect(self.refresh_cameras)
        panel.cameraChosen.connect(self._on_camera_chosen)
        panel.modelChosen.connect(self._load_model)
        panel.browseModelClicked.connect(self._browse_model)
        panel.yoloToggled.connect(self._on_yolo)
        panel.modeChosen.connect(lambda key: self._bridge.publish(SetModeRequest(key)))
        panel.startClicked.connect(self._on_start)
        panel.pauseResumeClicked.connect(self._on_pause_resume)
        panel.newGameClicked.connect(lambda: self._bridge.request(Trigger.NEW_GAME))
        panel.confirmClicked.connect(self._on_confirm)
        panel.takeBackClicked.connect(lambda: self._bridge.publish(TakeBackRequest()))
        panel.resyncClicked.connect(self._on_resync)
        panel.savePgnClicked.connect(self._on_save_pgn)

    # ------------------------------------------------------------------ #
    # Mirroring the FSM and the game
    # ------------------------------------------------------------------ #

    def _flags(self) -> ControlFlags:
        game = self._game_provider()
        return ControlFlags(
            pause_pending=self._bridge.pause_pending,
            homing_required=self._bridge.homing_required,
            pending_move=game is not None and game.pending_move is not None,
            human_move_ready=self._ready_move() is not None,
            has_moves=game is not None and bool(game.history),
            demo=self._demo,
            can_take_back=game is not None and take_back_plies(game.history, self._human_color()) > 0,
        )

    def _human_color(self) -> Optional[chess.Color]:
        status = self._bridge.status
        return status.human_color if status is not None else None

    def refresh_controls(self) -> None:
        """Enable and caption every control for the current FSM state."""
        controls = controls_for(self._bridge.state, self._flags())
        self.panel.apply_controls(controls)

    def refresh_game(self) -> None:
        """Redraw the board, the move list and the captured pieces from GameState."""
        game = self._game_provider()
        status = self._bridge.status
        human = status.human_color if status is not None and status.human_color is not None else self.panel.human_color
        self.board.set_white_at_bottom(human == chess.WHITE)
        if game is None:
            self.board.show_fen(chess.STARTING_FEN)
            self.board.set_check_square(None)
            self.board.set_last_move(None)
            self.panel.set_moves([])
            self.panel.set_captured("")
            return
        self.board.show_fen(game.fen())
        board = game.board
        self.board.set_check_square(board.king(board.turn) if board.is_check() else None)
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
        if event.current is not State.WAIT_HUMAN:  # an unfinished entry or a stale candidate means nothing elsewhere
            self._clear_entry()
            self._detector_candidate = None
            self.camera_view.set_candidate(None)
        if event.current is not State.ERROR_RECOVER:
            self.board.set_suspect_squares(())
            self.camera_view.set_suspect_squares(())
        if event.previous is State.GAME_OVER and event.current is not State.GAME_OVER:
            self.announcer.clear()  # a new game: the result banner goes
        self.refresh_game()
        self.refresh_controls()

    def _on_status(self, _status: FsmStatus) -> None:
        self.refresh_controls()

    def _on_rejected(self, event: RequestRejected) -> None:
        logger.info("request %s refused in %s", event.trigger.value, event.state.value)

    # ------------------------------------------------------------------ #
    # Entering the human's move
    # ------------------------------------------------------------------ #

    def _ready_move(self) -> Optional[chess.Move]:
        """The move Confirm would send: the one clicked on the board, else what the detector offers."""
        return self._entry.state.move or self._detector_candidate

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
        if self._demo and state.move is not None:
            self._on_confirm()  # the demo plays a clicked move at once: no Confirm
            return
        self.refresh_controls()

    def _on_confirm(self) -> None:
        move = self._ready_move()
        if move is None:
            return
        self._bridge.request(Trigger.HUMAN_MOVE, move=move)
        self._clear_entry()
        self._detector_candidate = None
        self.camera_view.set_candidate(None)
        self.refresh_controls()

    # ------------------------------------------------------------------ #
    # Announcements over the board
    # ------------------------------------------------------------------ #

    def _on_game_updated(self, event: GameUpdated) -> None:
        self.refresh_game()
        if event.move_uci is None:  # a take back: nothing was played
            self.announcer.clear()
            return
        self.announce_position(event)

    def announce_position(self, event: GameUpdated) -> None:
        """The banner for the position after a move: the end of the game, else a check, else nothing."""
        human = self._human_color()
        if event.game_over:
            kind, title = self._result_banner(event.result, human)
            reason = f"end.{event.termination}"
            self.announcer.announce(kind, title, tr(reason) if reason in STRINGS else "")
            return
        board = chess.Board(event.fen)
        if board.is_check():
            on_human = human is not None and board.turn == human
            self.announcer.announce(AnnounceKind.CHECK, tr("announce.check_on_human" if on_human else "announce.check"))

    @staticmethod
    def _result_banner(result: Optional[str], human: Optional[chess.Color]) -> tuple[AnnounceKind, str]:
        winner = {"1-0": chess.WHITE, "0-1": chess.BLACK}.get(result or "")
        if winner is None:
            return AnnounceKind.DRAW, tr("announce.draw")
        if human is None:  # no side chosen (should not happen in a game): say who won
            return AnnounceKind.WIN, tr("result.white_wins" if winner == chess.WHITE else "result.black_wins")
        return (AnnounceKind.WIN, tr("announce.win")) if winner == human else (AnnounceKind.LOSS, tr("announce.loss"))

    def _on_detector(self, event: DetectorStatus) -> None:
        game = self._game_provider()
        move: Optional[chess.Move] = None
        if event.candidate_uci is not None and game is not None:
            candidate = chess.Move.from_uci(event.candidate_uci)
            move = candidate if candidate in game.legal_moves else None
        self._detector_candidate = move
        self.camera_view.set_candidate(move)
        self.refresh_controls()

    def _on_suspects(self, event: SuspectSquares) -> None:
        squares = [chess.parse_square(name) for name in event.squares]
        self.board.set_suspect_squares(squares)
        self.camera_view.set_suspect_squares(squares)

    def _on_camera_status(self, event: CameraStatus) -> None:
        self.refresh_controls()  # the main window shows the notice

    # ------------------------------------------------------------------ #
    # Buttons
    # ------------------------------------------------------------------ #

    def _on_start(self) -> None:
        if self._demo:  # one click: the demo session switches the system on when it is off, then starts
            self.board.set_white_at_bottom(self.panel.human_color == chess.WHITE)
            self._bridge.publish(DemoStartRequest(self.panel.human_color))
            return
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

    def _on_yolo(self) -> None:
        self._bridge.request(Trigger.YOLO_ON if self._bridge.state is State.IDLE else Trigger.YOLO_OFF)
        self.refresh_controls()  # puts the switch back to what the FSM state says

    def _on_save_pgn(self) -> None:
        game = self._game_provider()
        if game is None:
            return
        path, _ = QFileDialog.getSaveFileName(self, tr("button.save_pgn"), "", tr("file.pgn_filter"))
        if path:
            Path(path).write_text(game.pgn(), encoding="utf-8")
            logger.info("PGN saved to %s", path)

    # ------------------------------------------------------------------ #
    # Camera and model
    # ------------------------------------------------------------------ #

    def refresh_cameras(self) -> None:
        """Scan for cameras (the button is enabled only where SPEC 8.1 allows it)."""
        cameras = self._directory.scan()
        self.panel.set_cameras(cameras, preferred(cameras, self._directory.remembered_name()))

    def _on_camera_chosen(self, camera: CameraInfo) -> None:
        self._directory.remember(camera.name)
        self._bridge.publish(SelectCameraRequest(camera.index, camera.name))

    def model_folder(self) -> Path:
        return self._settings.resolve_path(self._settings.vision.yolo.classes_file).parent

    def _model_files(self) -> list[Path]:
        folder = self.model_folder()
        found: list[Path] = []
        if folder.is_dir():
            for pattern in MODEL_NAME_FILTER.split():
                found.extend(sorted(folder.glob(pattern)))
        return found

    def refresh_models(self, current: Optional[str] = None) -> None:
        """List the model files of the model folder; ``current`` is the one that is loaded."""
        self.panel.set_models([str(path) for path in self._model_files()], current)

    def _browse_model(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, tr("label.model"), str(self.model_folder()), tr("file.model_filter"))
        if path:
            self._load_model(path)

    def _load_model(self, path: str) -> None:
        self._bridge.publish(LoadModelRequest(path))

    def _on_model_loaded(self, event: ModelLoaded) -> None:
        self.refresh_models(event.path)

    def _on_model_failed(self, event: ModelLoadFailed) -> None:
        logger.warning("model %s refused: %s", event.path, event.reason)
        QMessageBox.warning(self, tr("app.title"), tr("msg.model_load_error"))
        self._bridge.publish(UseFallbackRequest(self._ask("msg.ask_fallback")))

    # ------------------------------------------------------------------ #
    # Questions to the operator
    # ------------------------------------------------------------------ #

    def _on_resume_or_new(self, _event: ResumeOrNewAsked) -> None:
        self._bridge.publish(ResumeOrNewRequest(resume=self._ask("msg.resume_or_new")))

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
        buttons = {box.addButton(tr(f"piece.{chess.piece_symbol(t).upper()}"), QMessageBox.ButtonRole.AcceptRole): t
                   for t in PROMOTION_PIECES}
        box.addButton(tr("button.cancel"), QMessageBox.ButtonRole.RejectRole)
        box.exec()
        return buttons.get(box.clickedButton())  # type: ignore[call-overload]

    # ------------------------------------------------------------------ #
    # Calibration overlay shared with the Calibration tab
    # ------------------------------------------------------------------ #

    def set_calibration(self, calibration: Optional[BoardCalibration]) -> None:
        """Draw the saved calibration's grid on the camera view."""
        self.camera_view.set_calibration(calibration)

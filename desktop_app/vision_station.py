"""Vision station: the camera, the detector and the Move Detector thread, behind the Event Bus (SPEC 8, 2 rules 1 and 4).

It is the part of the hardware owner that deals with the camera. It owns

* the Camera Manager (one capture thread that keeps the newest frame; chosen by index, replaced when the operator picks
  another camera),
* the lens undistortion (SPEC 8.1): the intrinsics of the calibration file straighten every frame BEFORE anything looks at it, so
  the camera view, the clicked board corners, the homography and the detector all work on the same undistorted image,
* the observer that turns a frame into an ``ObservedGrid`` (the YOLO detector, or the OpenCV fallback) and the board
  calibration both need,
* the Move Detector and the one thread that feeds it.

It never decides what a lost camera or a detected move means for the game: it reports them (``CameraStatus`` and the two
callbacks, ``DetectorStatus``, ``PromotionChoiceAsked``, the ``on_move`` callback) and the hardware owner turns them into FSM
requests. The Move Detector runs only while ``may_detect()`` (the FSM's ``move_detector_enabled``) is true AND the owner has
enabled it, so the arm can never be mistaken for a hand (SPEC rule 4).

Threads: the capture thread (Camera Manager) and the vision thread (here). ``enable`` / ``disable`` / ``resolve_promotion`` may be
called from any thread; the Move Detector itself is only touched under one lock.
"""

from __future__ import annotations

import dataclasses
import logging
import threading
from pathlib import Path
from typing import Any, Callable, Optional, Protocol

import chess

from desktop_app.core.event_bus import EventBus
from desktop_app.core.ui_requests import (
    CameraStatus,
    DetectorStatus,
    ModelLoaded,
    ModelLoadFailed,
    PromotionChoiceAsked,
)
from desktop_app.utils.settings import CameraConfig, Settings, to_seconds
from desktop_app.vision.calibration import BoardCalibration, CalibrationError, rectify
from desktop_app.vision.camera_manager import CameraManager, Frame, OpenCvSource, SourceFactory
from desktop_app.vision.intrinsics import CameraIntrinsics
from desktop_app.vision.move_detector import DetectionResult, DetectionStatus, MoveDetector
from desktop_app.vision.observation import ObservedGrid
from desktop_app.vision.opencv_fallback import FallbackDetector
from desktop_app.vision.undistort import Undistorter, UndistortError, board_mismatch
from desktop_app.vision.yolo_detector import DetectorBackend, ModelError, YoloDetector, load_backend, load_class_names

logger = logging.getLogger(__name__)


class Observer(Protocol):
    """Frame (what the camera gave) -> the 64 squares."""

    def observe(self, frame: Any) -> ObservedGrid: ...


CameraSourceFactoryBuilder = Callable[[CameraConfig], SourceFactory]
BackendLoader = Callable[[Path], DetectorBackend]
FallbackBuilder = Callable[[BoardCalibration], Observer]
Preview = Callable[[chess.Move], chess.Board]


_UNREAD = object()  # the intrinsics have not been read from the calibration file yet


class VisionError(RuntimeError):
    """The vision station cannot do what was asked (no calibration, no frame, no detector...). The message says why."""


class _FallbackObserver:
    """The OpenCV fallback as an ``Observer``: rectify the frame with the board homography, then compare squares."""

    def __init__(self, detector: FallbackDetector, calibration: BoardCalibration, square_px: int) -> None:
        self._detector = detector
        self._calibration = calibration
        self._square_px = square_px

    def observe(self, frame: Any) -> ObservedGrid:
        return self._detector.observe(rectify(frame, self._calibration, self._square_px))


def default_source_builder(config: CameraConfig) -> SourceFactory:
    """The real camera: a ``cv2.VideoCapture`` opened (and reopened) by the Camera Manager."""
    return lambda: OpenCvSource(config)


class VisionStation:
    """Camera, observer and Move Detector. See the module docstring."""

    def __init__(
        self,
        bus: EventBus,
        settings: Settings,
        *,
        may_detect: Callable[[], bool],
        on_move: Callable[[chess.Move], None],
        on_camera_lost: Callable[[], None],
        on_camera_recovered: Callable[[], None],
        source_builder: Optional[CameraSourceFactoryBuilder] = None,
        backend_loader: Optional[BackendLoader] = None,
        fallback_builder: Optional[FallbackBuilder] = None,
    ) -> None:
        self._bus = bus
        self._settings = settings
        self._may_detect = may_detect
        self._on_move = on_move
        self._on_camera_lost = on_camera_lost
        self._on_camera_recovered = on_camera_recovered
        self._source_builder = source_builder if source_builder is not None else default_source_builder
        self._load_backend = backend_loader if backend_loader is not None else self._default_backend_loader
        self._build_fallback = fallback_builder if fallback_builder is not None else self._default_fallback_builder

        self._lock = threading.RLock()  # the Move Detector, the observer and the camera manager reference
        self._camera: Optional[CameraManager] = None
        self._camera_index: Optional[int] = None
        self._calibration: Optional[BoardCalibration] = None
        self._backend: Optional[DetectorBackend] = None
        self._model_path: Optional[str] = None
        self._fallback = False
        self._observer: Optional[Observer] = None
        self._observer_problem: Optional[str] = None  # why the observer is withheld although a detector is chosen
        self._undistorter: Optional[Undistorter] = None
        self._intrinsics_stamp: object = _UNREAD  # what the calibration file looked like when the intrinsics were last read
        self._frame_lock = threading.Lock()  # one undistortion per frame, shared by the GUI and the vision thread
        self._undistorted: Optional[tuple[int, Undistorter, Frame]] = None  # (raw sequence, undistorter, result)
        self._undistort_error_logged: Optional[tuple[int, int]] = None
        self._detector = MoveDetector(settings.vision.move_detector, settings.vision.yolo.trusted_confidence)
        self._last_status: Optional[tuple[object, ...]] = None
        self._asked_promotion = False
        self._error_logged = False

        self._active = threading.Event()  # set while the detector is enabled, and once more by stop() to free the thread
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._poll_s = to_seconds(settings.vision.camera.read_poll_ms)
        self._join_s = to_seconds(settings.timeouts.thread_join_ms)

    # ------------------------------------------------------------------ #
    # Lifecycle
    # ------------------------------------------------------------------ #

    def start(self) -> None:
        """Start the vision thread, and the camera when ``vision.camera.device_index`` already names one."""
        if self._thread is not None:
            return
        self._stop.clear()
        self._active.clear()
        self.reload_intrinsics(force=True)  # the camera view must be undistorted from the first frame, before the corners are picked
        self._thread = threading.Thread(target=self._run, name="vision-station", daemon=True)
        self._thread.start()
        configured = self._settings.vision.camera.device_index
        if configured is not None:
            self.select_camera(configured)

    def stop(self) -> None:
        self._stop.set()
        self._active.set()  # frees the thread if it waits for an enable
        thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(timeout=self._join_s)
        with self._lock:
            camera, self._camera = self._camera, None
        if camera is not None:
            camera.stop()

    # ------------------------------------------------------------------ #
    # Camera
    # ------------------------------------------------------------------ #

    def select_camera(self, index: int) -> None:
        """Use camera ``index``: the old manager is stopped, a new one is started (the caller checked the FSM allows it)."""
        config = dataclasses.replace(self._settings.vision.camera, device_index=index)
        manager = CameraManager(
            config,
            self._source_builder(config),
            on_lost=self._camera_lost,
            on_recovered=self._camera_recovered,
        )
        with self._lock:
            old, self._camera, self._camera_index = self._camera, manager, index
        if old is not None:
            old.stop()  # outside the lock: its thread may be in a callback that wants it
        manager.start()
        logger.info("camera %d selected", index)

    @property
    def camera_index(self) -> Optional[int]:
        return self._camera_index

    @property
    def has_camera(self) -> bool:
        return self._camera is not None

    @property
    def camera_lost(self) -> bool:
        camera = self._camera
        return camera is not None and camera.lost

    def latest(self) -> Optional[Frame]:
        """The newest frame, UNDISTORTED when camera intrinsics exist (the GUI's ``frame_provider`` and the detector's input).

        ``None`` without a camera, before the first frame or while lost. When the intrinsics do not fit the frame size (logged once)
        the RAW frame is returned, with ``undistort_id`` None, so the operator still sees the camera; :meth:`observe` and the Move
        Detector refuse such a frame, because the board corners belong to the undistorted image.
        """
        raw = self.latest_raw()
        if raw is None:
            return None
        self.reload_intrinsics()  # picks up intrinsics saved (or restored) by the Calibration tab while running
        undistorter = self._undistorter
        if undistorter is None:
            return raw
        with self._frame_lock:
            cached = self._undistorted
            if cached is not None and cached[0] == raw.sequence and cached[1] is undistorter:
                return cached[2]
            try:
                image = undistorter.undistort(raw.image)
            except UndistortError as exc:
                size = tuple(raw.image.shape[:2])
                if self._undistort_error_logged != size:
                    self._undistort_error_logged = size  # type: ignore[assignment]
                    logger.error("frames cannot be undistorted, the detector is refused them: %s", exc)
                return raw
            frame = dataclasses.replace(raw, image=image, undistort_id=undistorter.fingerprint)
            self._undistorted = (raw.sequence, undistorter, frame)
            return frame

    def latest_raw(self) -> Optional[Frame]:
        """The newest frame exactly as the camera gave it (the camera intrinsics are measured on these), or ``None``."""
        camera = self._camera
        return camera.latest() if camera is not None else None

    # ------------------------------------------------------------------ #
    # Intrinsics (lens undistortion)
    # ------------------------------------------------------------------ #

    @property
    def undistorting(self) -> bool:
        """True while frames are undistorted (camera intrinsics are loaded)."""
        return self._undistorter is not None

    @property
    def intrinsics_id(self) -> Optional[str]:
        """Fingerprint of the intrinsics in use (what a board calibration must have been picked on), ``None`` = raw frames."""
        undistorter = self._undistorter
        return undistorter.fingerprint if undistorter is not None else None

    def reload_intrinsics(self, *, force: bool = False) -> bool:
        """Read the camera intrinsics from the calibration file when it changed (or ``force``). True when the setting in use changed.

        No intrinsics in the file (or an unusable part) means no undistortion, with a warning: the pipeline then works on raw frames, as
        before intrinsics existed. A board calibration picked on an undistorted image does not fit raw frames and is refused by
        :meth:`set_calibration` / the observer, so the corners have to be clicked again.
        """
        path = self._settings.calibration_path
        try:
            stat = path.stat()
            stamp: object = (stat.st_mtime_ns, stat.st_size)
        except OSError:
            stamp = None
        with self._lock:
            if not force and stamp == self._intrinsics_stamp:
                return False
            self._intrinsics_stamp = stamp
            intrinsics: Optional[CameraIntrinsics] = None
            try:
                intrinsics = CameraIntrinsics.load(path)
            except CalibrationError as exc:
                logger.warning("camera intrinsics unusable, frames are NOT undistorted: %s", exc)
            else:
                if intrinsics is None:
                    logger.warning(
                        "no camera intrinsics in %s: frames are NOT undistorted (measure them in the Calibration tab, "
                        "then click the four board corners again)",
                        path,
                    )
            before = self.intrinsics_id
            self._undistorter = Undistorter(intrinsics) if intrinsics is not None else None
            changed = before != self.intrinsics_id
            if changed:
                self._undistorted = None
                self._undistort_error_logged = None
                if intrinsics is not None:
                    logger.info("frames are undistorted with the camera intrinsics (RMS %.3f px)", intrinsics.rms_px)
                self._rebuild_observer()  # a board calibration picked on another image must not stay in use
            return changed

    def _camera_lost(self) -> None:
        self._bus.publish(CameraStatus(lost=True))
        self._on_camera_lost()

    def _camera_recovered(self) -> None:
        self._bus.publish(CameraStatus(lost=False))
        self._on_camera_recovered()

    # ------------------------------------------------------------------ #
    # Calibration, model, fallback
    # ------------------------------------------------------------------ #

    @property
    def calibration(self) -> Optional[BoardCalibration]:
        return self._calibration

    def load_calibration(self) -> BoardCalibration:
        """Read the saved board calibration (the CALIBRATE state).

        Raises:
            VisionError: there is none yet, or the file is unusable.
        """
        path = self._settings.calibration_path
        self.reload_intrinsics(force=True)  # the corners are checked against the intrinsics that are in the file now
        try:
            calibration = BoardCalibration.load(path, self._settings.vision.calibration.corner_margin_squares)
        except CalibrationError as exc:
            raise VisionError(f"the board calibration {path} is unusable: {exc}") from exc
        if calibration is None:
            raise VisionError(f"there is no board calibration at {path} (use the Calibration tab)")
        self.set_calibration(calibration)
        return calibration

    def set_calibration(self, calibration: BoardCalibration) -> None:
        """Use ``calibration`` for the detector. Its corners must have been picked on the image this station produces.

        Raises:
            VisionError: the corners were clicked on another image (raw vs undistorted, or other intrinsics): click them again.
        """
        with self._lock:
            problem = board_mismatch(getattr(calibration, "intrinsics_id", None), self.intrinsics_id)
            if problem is not None:
                self._calibration = None
                self._rebuild_observer()
                raise VisionError(f"the board calibration does not fit the camera image: {problem}")
            self._calibration = calibration
            self._rebuild_observer()

    @property
    def observer_ready(self) -> bool:
        return self._observer is not None

    @property
    def using_fallback(self) -> bool:
        return self._fallback

    @property
    def model_path(self) -> Optional[str]:
        return self._model_path

    def load_model(self, path: str) -> bool:
        """Load a YOLO model (SPEC 8.2). Publishes ``ModelLoaded`` or ``ModelLoadFailed``; a refused model leaves the old one."""
        try:
            load_class_names(self._settings.resolve_path(self._settings.vision.yolo.classes_file))
            backend = self._load_backend(Path(path))
        except (ModelError, OSError) as exc:
            logger.warning("model %s refused: %s", path, exc)
            self._bus.publish(ModelLoadFailed(path, str(exc)))
            return False
        with self._lock:
            self._backend, self._model_path, self._fallback = backend, path, False
            self._rebuild_observer()
        logger.info("model %s loaded", path)
        self._bus.publish(ModelLoaded(path))
        return True

    @property
    def detector_chosen(self) -> bool:
        """A model is loaded or the operator accepted the fallback (the board calibration may still be missing)."""
        return self._backend is not None or self._fallback

    def use_fallback(self) -> bool:
        """Switch to the OpenCV fallback (the operator accepted it). False, with the reason logged, when it cannot be built."""
        with self._lock:
            if self._calibration is None:
                logger.error("the OpenCV fallback needs the board calibration, which is not loaded")
                return False
            self._fallback = True
            self._rebuild_observer()
            ready = self._observer is not None
            if not ready:
                self._fallback = False
        if ready:
            logger.warning("running on the OpenCV fallback: colours only, no piece types (SPEC 8.4)")
        return ready

    def _rebuild_observer(self) -> None:
        """The observer that fits the current backend or fallback and the calibration (caller holds the lock)."""
        self._observer_problem = None
        if self._calibration is not None:
            problem = board_mismatch(getattr(self._calibration, "intrinsics_id", None), self.intrinsics_id)
            if problem is not None:
                logger.error("the board calibration is not used: %s", problem)
                self._observer_problem = problem
                self._observer = None
                return
        if self._calibration is None:
            self._observer = None
        elif self._fallback:
            try:
                self._observer = self._build_fallback(self._calibration)
            except (VisionError, OSError, ValueError) as exc:
                logger.error("the OpenCV fallback cannot be built: %s", exc)
                self._observer = None
        elif self._backend is not None:
            self._observer = YoloDetector(self._backend, self._calibration, self._settings.vision.yolo)
        else:
            self._observer = None

    def _default_backend_loader(self, path: Path) -> DetectorBackend:
        return load_backend(path, self._settings.vision.yolo)

    def _default_fallback_builder(self, calibration: BoardCalibration) -> Observer:
        import cv2  # local: only the fallback reads the empty-board picture

        cfg = self._settings.vision
        empty_path = self._settings.resolve_path(cfg.calibration.dir) / cfg.calibration.empty_file
        empty = cv2.imread(str(empty_path))
        if empty is None:
            raise VisionError(f"the empty-board picture {empty_path} is missing (save it in the Calibration tab)")
        rectified = rectify(empty, calibration, cfg.fallback.warp_square_px)
        detector = FallbackDetector(cfg.fallback, rectified, calibration.squares_per_side)
        return _FallbackObserver(detector, calibration, cfg.fallback.warp_square_px)

    # ------------------------------------------------------------------ #
    # Looking at the board once (SETUP_CHECK, VERIFY)
    # ------------------------------------------------------------------ #

    def observe(self, frame: Frame) -> ObservedGrid:
        """The grid of one frame (a frame from :meth:`latest`, i.e. already undistorted).

        Raises:
            VisionError: no detector is ready (no model and no fallback, or no calibration).
        """
        observer = self._observer
        if observer is None:
            if self._observer_problem is not None:
                raise VisionError(f"no detector is ready: {self._observer_problem}")
            raise VisionError("no detector is ready (load a model or accept the OpenCV fallback, and calibrate the board)")
        self._check_frame_image(frame)
        return observer.observe(frame.image)

    def _check_frame_image(self, frame: Frame) -> None:
        """Refuse a frame that is not the image the pipeline works on (raw vs undistorted, or undistorted under other intrinsics).

        Raises:
            VisionError: the frame's ``undistort_id`` differs from the intrinsics in use (a frame the intrinsics could not be applied
                to, e.g. of another size, is such a frame).
        """
        applied = getattr(frame, "undistort_id", None)  # a test double of a frame has no such field: a raw frame
        expected = self.intrinsics_id
        if applied != expected:
            if expected is not None and applied is None:
                raise VisionError("the frame is not undistorted (its size does not fit the camera intrinsics): measure the intrinsics at this resolution")
            raise VisionError("the frame does not belong to the camera intrinsics in use")

    # ------------------------------------------------------------------ #
    # The Move Detector
    # ------------------------------------------------------------------ #

    def enable(self, board: chess.Board, preview: Preview) -> bool:
        """Watch for the human's move on ``board`` (WAIT_HUMAN). False when there is nothing to watch with."""
        with self._lock:
            if self._observer is None or self._camera is None:
                logger.warning("the Move Detector cannot start: %s", "no camera" if self._camera is None else "no detector")
                return False
            self._detector.enable(board, preview)
            self._last_status = None
            self._asked_promotion = False
            self._error_logged = False
        self._active.set()
        return True

    def disable(self) -> None:
        """Lock the Move Detector (every state but WAIT_HUMAN). Prompt: the next frame is already ignored."""
        self._active.clear()
        with self._lock:
            self._detector.disable()
            self._last_status = None

    @property
    def detector_enabled(self) -> bool:
        return self._detector.enabled

    def resolve_promotion(self, piece_type: int) -> chess.Move:
        """The operator's choice after ``PromotionChoiceAsked``. Raises ``RuntimeError`` / ``ValueError`` when none is waiting."""
        with self._lock:
            move = self._detector.resolve_promotion(piece_type)
        self._active.clear()
        return move

    def _run(self) -> None:
        sequence = 0
        while not self._stop.is_set():
            self._active.wait()
            if self._stop.is_set():
                return
            frame = self.latest()
            if frame is None or frame.sequence == sequence:
                self._stop.wait(self._poll_s)
                continue
            sequence = frame.sequence
            if not self._may_detect():
                continue
            self._look(frame)

    def _look(self, frame: Frame) -> None:
        observer = self._observer
        if observer is None:
            return
        try:
            self._check_frame_image(frame)
            grid = observer.observe(frame.image)  # the slow part, outside the lock: disable() stays prompt
            with self._lock:
                if not self._detector.enabled or not self._may_detect():
                    return
                result = self._detector.update(grid, frame.timestamp_s)
        except Exception:  # noqa: BLE001 - a broken detector must not kill the thread; the operator still has Confirm
            if not self._error_logged:
                self._error_logged = True
                logger.exception("the detector failed on a frame; manual Confirm still works")
            return
        self._report(result)

    def _report(self, result: DetectionResult) -> None:
        candidate = result.move.uci() if result.move is not None else None
        status = (result.stable_frames, result.required_frames, candidate, result.needs_promotion_choice)
        if status != self._last_status or result.no_match_warning:
            self._last_status = status
            self._bus.publish(
                DetectorStatus(
                    stable_frames=result.stable_frames,
                    required_frames=result.required_frames,
                    candidate_uci=candidate,
                    no_match_warning=result.no_match_warning,
                    needs_promotion_choice=result.needs_promotion_choice,
                )
            )
        if result.status is DetectionStatus.PROMOTION_CHOICE:
            if not self._asked_promotion:
                self._asked_promotion = True
                self._bus.publish(PromotionChoiceAsked())
        else:
            self._asked_promotion = False
        if result.ready and result.move is not None:
            self._active.clear()  # the detector locked itself: one move is reported once
            self._on_move(result.move)

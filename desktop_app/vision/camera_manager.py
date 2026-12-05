"""Camera Manager (SPEC 8.1): one thread that always keeps the latest frame.

* Other modules never read the camera; they ask ``latest()`` for the newest frame (older ones are dropped).
* A camera that gives no frame for ``vision.camera.lost_frame_timeout_ms`` is LOST: ``on_lost`` is called once, and the manager
  keeps trying to reopen it every ``reopen_interval_ms``; ``on_recovered`` is called when frames flow again. The caller maps
  the first to the FSM alarm CAMERA_LOST (msg.camera_lost); the manager itself never decides what to do about it.
* The source is a ``FrameSource`` made by a factory, so tests use a fake one and the real one (``OpenCvSource``) imports OpenCV
  only when it is opened. The real source locks exposure, white balance and focus after opening (``lock_auto_adjust``,
  ``vision.camera.lock_auto_adjust``), so the brightness the OpenCV fallback compares does not drift with the automatic adjustment.
* Scanning for cameras is not done here (SPEC 8.1: only in INIT, ERROR_RECOVER or while the dialog is open, never while the
  robot runs); the caller chooses the index.

No Qt: the callbacks run in the capture thread, and the GUI turns them into queued signals through the Event Bus.
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Optional, Protocol

from desktop_app.utils.settings import CameraConfig, to_seconds

logger = logging.getLogger(__name__)


class CameraError(RuntimeError):
    """The camera cannot be opened."""


class FrameSource(Protocol):
    def read(self) -> Optional[Any]:
        """The next frame (a NumPy image), or ``None`` when there is none right now. Raises ``CameraError`` when it is gone."""
        ...

    def release(self) -> None:
        ...


SourceFactory = Callable[[], FrameSource]


@dataclass(frozen=True)
class Frame:
    image: Any
    timestamp_s: float
    sequence: int  # counts from 1 since the manager started
    undistort_id: Optional[str] = None  # fingerprint of the intrinsics the image was undistorted with; None = the raw image


@dataclass(frozen=True)
class LockedProperty:
    name: str  # "exposure", "white_balance_temperature" or "focus"
    auto_off: bool  # the backend accepted switching the automatic adjustment off
    value: Optional[float]  # the value the camera reports after the lock; None = the camera has no such property
    accepted: bool  # the backend accepted the locked value


# Value of CAP_PROP_AUTO_EXPOSURE that means "manual", per backend: V4L2 takes the raw control (1 = manual), DirectShow and Media
# Foundation take 0 (= not automatic). Other backends get 0 as well; the log says when it is refused.
_MANUAL_EXPOSURE_BY_BACKEND = {"V4L2": 1.0}
_MANUAL_EXPOSURE_DEFAULT = 0.0


def lock_auto_adjust(capture: Any, cv2: Any, config: CameraConfig) -> tuple[LockedProperty, ...]:
    """Turn off auto exposure, auto white balance and autofocus of an open ``cv2.VideoCapture`` (SPEC 8.1), best effort.

    First ``lock_after_frames`` frames are read and dropped so the automatic adjustment settles on the scene. Then, per property,
    the automatic mode is switched off and the value is written back: the configured one, or (null) the one the camera settled on.
    Writing the value matters: on DirectShow it is what really puts the control in manual mode. Each property a camera or backend
    refuses gets a warning; nothing raises, because a camera without these controls still gives usable frames.
    """
    for _ in range(config.lock_after_frames):
        capture.read()
    backend = _backend_name(capture)
    manual_exposure = _MANUAL_EXPOSURE_BY_BACKEND.get(backend, _MANUAL_EXPOSURE_DEFAULT)
    plan = (
        ("exposure", cv2.CAP_PROP_AUTO_EXPOSURE, manual_exposure, cv2.CAP_PROP_EXPOSURE, config.exposure),
        ("white_balance_temperature", cv2.CAP_PROP_AUTO_WB, 0.0, cv2.CAP_PROP_WB_TEMPERATURE, config.white_balance_temperature),
        ("focus", cv2.CAP_PROP_AUTOFOCUS, 0.0, cv2.CAP_PROP_FOCUS, config.focus),
    )
    report: list[LockedProperty] = []
    for name, auto_prop, manual_value, value_prop, wanted in plan:
        auto_off = bool(capture.set(auto_prop, manual_value))
        settled = capture.get(value_prop)
        target = wanted if wanted is not None else settled
        accepted = bool(capture.set(value_prop, target)) if _has_value(target) else False
        reported = capture.get(value_prop)
        # a refused value is not reported: OpenCV answers -1 or 0 for a property the camera lacks, which looks like a real value
        value = float(reported) if accepted and _has_value(reported) else None
        report.append(LockedProperty(name, auto_off, value, accepted))
        if not auto_off or not accepted:
            logger.warning(
                "camera (%s): could not lock %s (automatic off: %s, value written: %s); it may still change with the light",
                backend, name, auto_off, accepted,
            )
    logger.info(
        "camera locked (%s): %s. Put a value in vision.camera of settings.yaml to get the same picture on every start",
        backend,
        ", ".join(f"{p.name} {p.value:g}" if p.value is not None else f"{p.name} not supported" for p in report),
    )
    return tuple(report)


def _backend_name(capture: Any) -> str:
    try:
        return str(capture.getBackendName())
    except Exception:  # noqa: BLE001 - an old OpenCV or a backend without a name: the default manual value is used
        return "unknown"


def _has_value(value: Any) -> bool:
    """A number OpenCV can write back: not None and not NaN (exposure is often negative, so the sign says nothing)."""
    return value is not None and value == value


class OpenCvSource:
    """A webcam through ``cv2.VideoCapture``."""

    def __init__(self, config: CameraConfig) -> None:
        if config.device_index is None:
            raise CameraError("no camera is chosen (vision.camera.device_index is null)")
        import cv2  # local: OpenCV is only needed when a real camera is opened

        self._cv2 = cv2
        self._capture = cv2.VideoCapture(config.device_index)
        if not self._capture.isOpened():
            self._capture.release()
            raise CameraError(f"cannot open camera {config.device_index}")
        self._capture.set(cv2.CAP_PROP_FRAME_WIDTH, config.frame_width_px)
        self._capture.set(cv2.CAP_PROP_FRAME_HEIGHT, config.frame_height_px)
        self._capture.set(cv2.CAP_PROP_FPS, config.fps_hz)
        if config.lock_auto_adjust:
            lock_auto_adjust(self._capture, cv2, config)

    def read(self) -> Optional[Any]:
        ok, image = self._capture.read()
        return image if ok else None

    def release(self) -> None:
        self._capture.release()


class CameraManager:
    def __init__(
        self,
        config: CameraConfig,
        source_factory: SourceFactory,
        *,
        on_lost: Optional[Callable[[], None]] = None,
        on_recovered: Optional[Callable[[], None]] = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._cfg = config
        self._factory = source_factory
        self._on_lost = on_lost
        self._on_recovered = on_recovered
        self._clock = clock
        self._lock = threading.Lock()
        self._latest: Optional[Frame] = None
        self._sequence = 0
        self._lost = False
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    # ------------------------------------------------------------------ public

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="camera-manager", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None:
            thread.join()
        self._thread = None

    def latest(self) -> Optional[Frame]:
        """The newest frame, or ``None`` before the first one (and after the camera was lost, until it is back)."""
        with self._lock:
            return None if self._lost else self._latest

    @property
    def lost(self) -> bool:
        with self._lock:
            return self._lost

    # ------------------------------------------------------------------ thread

    def _run(self) -> None:
        source: Optional[FrameSource] = None
        last_frame_at = self._clock()
        next_open_at = last_frame_at
        poll = to_seconds(self._cfg.read_poll_ms)
        timeout = to_seconds(self._cfg.lost_frame_timeout_ms)
        try:
            while not self._stop.is_set():
                now = self._clock()
                if source is None and now >= next_open_at:
                    source = self._open()
                    if source is None:
                        next_open_at = now + to_seconds(self._cfg.reopen_interval_ms)
                image = None
                if source is not None:
                    try:
                        image = source.read()
                    except CameraError as exc:
                        logger.warning("camera read failed: %s", exc)
                        source.release()
                        source = None
                        next_open_at = now + to_seconds(self._cfg.reopen_interval_ms)
                if image is not None:
                    last_frame_at = now
                    self._publish(image, now)
                elif now - last_frame_at >= timeout:
                    self._mark_lost()
                    if source is not None:  # open but silent: drop it so that the next attempt starts from scratch
                        source.release()
                        source = None
                        next_open_at = now + to_seconds(self._cfg.reopen_interval_ms)
                if image is None:
                    self._stop.wait(poll)
        finally:
            if source is not None:
                source.release()

    def _open(self) -> Optional[FrameSource]:
        try:
            source = self._factory()
        except CameraError as exc:
            logger.warning("cannot open the camera: %s", exc)
            return None
        logger.info("camera opened")
        return source

    def _publish(self, image: Any, now: float) -> None:
        with self._lock:
            self._sequence += 1
            self._latest = Frame(image, now, self._sequence)
            recovered = self._lost
            self._lost = False
        if recovered:
            logger.info("camera recovered")
            if self._on_recovered is not None:
                self._on_recovered()

    def _mark_lost(self) -> None:
        with self._lock:
            already = self._lost
            self._lost = True
        if not already:
            logger.error("camera lost")
            if self._on_lost is not None:
                self._on_lost()

"""Which cameras the operating system has, by name (SPEC 8.1: "store the camera by device name, not just index").

The Camera Manager opens a camera by index; people recognise one by its name. ``scan`` lists the cameras with both, the
chosen name is remembered between runs, and the operator confirms the choice with the live preview. The list comes from Qt's
device list (``QMediaDevices``); its order is the index offered to OpenCV, which matches on the common platforms but is not
guaranteed, which is why the preview is the final check.

Scanning is done only on request (the Refresh button, enabled by the button policy): never while the robot runs.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Optional, Protocol, Sequence

from PySide6.QtCore import QSettings

logger = logging.getLogger(__name__)

SETTINGS_ORGANIZATION = "ChessRobot"
SETTINGS_APPLICATION = "Desktop"
LAST_CAMERA_KEY = "last_camera_name"


@dataclass(frozen=True)
class CameraInfo:
    index: int  # what the Camera Manager opens
    name: str  # what the operating system calls it


class CameraDirectory(Protocol):
    def scan(self) -> Sequence[CameraInfo]: ...

    def remembered_name(self) -> Optional[str]: ...

    def remember(self, name: str) -> None: ...


class QtCameraDirectory:
    """The real directory: Qt's device list, and QSettings for the remembered name."""

    def scan(self) -> Sequence[CameraInfo]:
        try:
            from PySide6.QtMultimedia import QMediaDevices
        except ImportError:  # QtMultimedia is part of PySide6 Addons; without it there is simply no list
            logger.warning("QtMultimedia is not available: no camera list")
            return ()
        return tuple(CameraInfo(index, device.description()) for index, device in enumerate(QMediaDevices.videoInputs()))

    def remembered_name(self) -> Optional[str]:
        value = QSettings(SETTINGS_ORGANIZATION, SETTINGS_APPLICATION).value(LAST_CAMERA_KEY, None)
        return str(value) if value else None

    def remember(self, name: str) -> None:
        QSettings(SETTINGS_ORGANIZATION, SETTINGS_APPLICATION).setValue(LAST_CAMERA_KEY, name)


def preferred(cameras: Sequence[CameraInfo], remembered: Optional[str]) -> Optional[CameraInfo]:
    """The camera to preselect: the remembered one by name (whatever index it has now), else none (the operator chooses)."""
    for camera in cameras:
        if remembered is not None and camera.name == remembered:
            return camera
    return None

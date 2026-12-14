"""Decoupled CameraDriver for physical AgileX Piper stations (Intel RealSense RGB/RGB-D and OpenCV UVC)."""

from __future__ import annotations

from collections.abc import Sequence
import threading
import time
from typing import Any, Literal

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator

from evoab.embody.runtime import pose_from_matrix
from evoab.envs.protocol.contracts import CameraDescription, FiniteFloat, RequestRejected
from evoab.envs.protocol.snapshots import CameraFrame


class PiperCameraIntrinsicsConfig(BaseModel):
    """Pinhole intrinsics override when calibrated offline."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    fx: FiniteFloat = Field(gt=0)
    fy: FiniteFloat = Field(gt=0)
    cx: FiniteFloat
    cy: FiniteFloat


class PiperCameraConfig(BaseModel):
    """Configuration for one scene or wrist camera attached to a Piper host."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    name: str = Field(default="head", min_length=1)
    role: Literal["scene", "wrist"] = "scene"
    backend: Literal["realsense", "opencv"] = "realsense"
    serial_number: str | None = None
    device_index: int = Field(default=0, ge=0)
    width: int = Field(default=640, ge=160)
    height: int = Field(default=480, ge=120)
    fps: int = Field(default=30, ge=1, le=120)
    enable_depth: bool = False
    intrinsics: PiperCameraIntrinsicsConfig | None = None
    extrinsics_world_from_camera: list[list[FiniteFloat]] | None = None

    @model_validator(mode="after")
    def _validate_cam(self):
        if self.extrinsics_world_from_camera is not None:
            if len(self.extrinsics_world_from_camera) != 4 or any(
                len(row) != 4 for row in self.extrinsics_world_from_camera
            ):
                raise ValueError("extrinsics_world_from_camera must be a 4x4 homogeneous matrix")
            pose_from_matrix(self.extrinsics_world_from_camera)
        if self.backend == "opencv" and self.enable_depth:
            raise ValueError("OpenCV UVC backend supports RGB only; use backend='realsense' for enable_depth=True")
        return self

    @property
    def has_calibration(self) -> bool:
        return self.extrinsics_world_from_camera is not None and (
            self.intrinsics is not None or self.backend == "realsense"
        )


def _build_calibration_arrays(
    intr: PiperCameraIntrinsicsConfig,
    extrinsics_matrix: Sequence[Sequence[float]],
) -> tuple[np.ndarray, np.ndarray]:
    fx, fy, cx, cy = float(intr.fx), float(intr.fy), float(intr.cx), float(intr.cy)
    intrinsic_k = np.array(
        [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    t_world_from_optical = np.array(
        [[float(v) for v in row] for row in extrinsics_matrix],
        dtype=np.float64,
    )
    return intrinsic_k, t_world_from_optical


class _OpenCVCamera:
    def __init__(self, config: PiperCameraConfig) -> None:
        import cv2

        self._cv2 = cv2
        self._config = config
        self._cap = cv2.VideoCapture(config.device_index)
        if not self._cap.isOpened():
            raise RuntimeError(f"Failed to open OpenCV camera device {config.device_index}")
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.height)
        self._cap.set(cv2.CAP_PROP_FPS, config.fps)
        self._intrinsic_k: np.ndarray | None = None
        self._extrinsic_t: np.ndarray | None = None
        if config.intrinsics is not None and config.extrinsics_world_from_camera is not None:
            self._intrinsic_k, self._extrinsic_t = _build_calibration_arrays(
                config.intrinsics,
                config.extrinsics_world_from_camera,
            )

    def read(self) -> CameraFrame:
        ok, bgr = self._cap.read()
        if not ok or bgr is None:
            raise RuntimeError(f"Failed to read RGB frame from OpenCV camera {self._config.name!r}")
        rgb = np.ascontiguousarray(self._cv2.cvtColor(bgr, self._cv2.COLOR_BGR2RGB))
        return CameraFrame(
            rgb=rgb,
            intrinsic_K=self._intrinsic_k,
            T_world_from_optical=self._extrinsic_t,
        )

    def close(self) -> None:
        self._cap.release()


class _RealSenseCamera:
    def __init__(self, config: PiperCameraConfig) -> None:
        import pyrealsense2 as rs

        self._rs = rs
        self._config = config
        self._pipeline = rs.pipeline()
        rs_cfg = rs.config()
        if config.serial_number:
            rs_cfg.enable_device(str(config.serial_number))
        rs_cfg.enable_stream(rs.stream.color, config.width, config.height, rs.format.rgb8, config.fps)
        if config.enable_depth:
            rs_cfg.enable_stream(rs.stream.depth, config.width, config.height, rs.format.z16, config.fps)
        profile = self._pipeline.start(rs_cfg)
        self._align = rs.align(rs.stream.color) if config.enable_depth else None
        self._depth_scale = (
            float(profile.get_device().first_depth_sensor().get_depth_scale())
            if config.enable_depth
            else 0.001
        )
        color_intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        eff_intr = config.intrinsics or PiperCameraIntrinsicsConfig(
            fx=float(color_intr.fx),
            fy=float(color_intr.fy),
            cx=float(color_intr.ppx),
            cy=float(color_intr.ppy),
        )
        self._intrinsic_k: np.ndarray | None = None
        self._extrinsic_t: np.ndarray | None = None
        if config.extrinsics_world_from_camera is not None:
            self._intrinsic_k, self._extrinsic_t = _build_calibration_arrays(
                eff_intr,
                config.extrinsics_world_from_camera,
            )

    def read(self) -> CameraFrame:
        frames = self._pipeline.wait_for_frames(2000)
        if self._align is not None:
            frames = self._align.process(frames)
        color = frames.get_color_frame()
        if not color:
            raise RuntimeError(f"Missing RealSense color frame on camera {self._config.name!r}")
        rgb = np.ascontiguousarray(np.asanyarray(color.get_data()), dtype=np.uint8)
        depth_m = None
        if self._config.enable_depth:
            depth = frames.get_depth_frame()
            if not depth:
                raise RuntimeError(f"Missing RealSense depth frame on camera {self._config.name!r}")
            raw_depth = np.asanyarray(depth.get_data()).astype(np.float32) * np.float32(self._depth_scale)
            depth_m = np.where((raw_depth > 0.0) & np.isfinite(raw_depth), raw_depth, 0.0).astype(np.float32)
        return CameraFrame(
            rgb=rgb,
            depth_m=depth_m,
            intrinsic_K=self._intrinsic_k,
            T_world_from_optical=self._extrinsic_t,
        )

    def close(self) -> None:
        self._pipeline.stop()


class PiperCameraDriver:
    """Thread-safe ``CameraDriver`` managing RealSense and OpenCV cameras for Piper stations."""

    def __init__(self, configs: Sequence[PiperCameraConfig]) -> None:
        names = [cfg.name for cfg in configs]
        if len(names) != len(set(names)):
            raise ValueError("Camera names must be unique")
        self._configs = tuple(configs)
        self._lock = threading.Lock()
        self._readers: dict[str, Any] = {}
        try:
            for cfg in self._configs:
                self._readers[cfg.name] = (
                    _RealSenseCamera(cfg) if cfg.backend == "realsense" else _OpenCVCamera(cfg)
                )
        except BaseException:
            self.close()
            raise

    def describe(self) -> list[CameraDescription]:
        return [
            CameraDescription(
                name=cfg.name,
                role=cfg.role,
                has_depth=cfg.enable_depth,
                has_calibration=cfg.has_calibration,
            )
            for cfg in self._configs
        ]

    def capture(self, cameras: list[str] | None = None) -> tuple[float, dict[str, CameraFrame]]:
        selected = [cfg.name for cfg in self._configs] if cameras is None else cameras
        unknown = set(selected) - set(self._readers)
        if unknown:
            raise RequestRejected(f"Unknown Piper camera(s): {', '.join(sorted(unknown))}")
        with self._lock:
            frames = {name: self._readers[name].read() for name in selected}
            captured_at = time.time()
        return captured_at, frames

    def close(self) -> None:
        with self._lock:
            for reader in self._readers.values():
                try:
                    reader.close()
                except Exception:  # noqa: BLE001 - close remaining cameras
                    pass
            self._readers.clear()

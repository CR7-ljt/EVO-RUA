"""Unified multi-view RGB-D camera API (Intel RealSense, Orbbec DaBai DC1, and OpenCV UVC)."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import ctypes as ct
from dataclasses import dataclass
from functools import lru_cache
import os
from pathlib import Path
import threading
import time
from typing import Any, Literal

import numpy as np


def _require_cv2():
    try:
        import cv2
    except ImportError as err:
        raise RuntimeError("Camera image decoding/rectification requires `pip install opencv-python`") from err
    return cv2


@dataclass(frozen=True)
class CameraSpec:
    """Declarative configuration for one overhead scene or wrist camera."""

    name: str
    backend: Literal["realsense", "orbbec_dabai", "opencv"] = "realsense"
    role: Literal["scene", "wrist"] = "scene"
    parent_arm: str | None = None
    serial_number: str | None = None
    device_index: int = 0
    width: int = 640
    height: int = 480
    fps: int = 30
    enable_depth: bool = True
    depth_width: int | None = None
    depth_height: int | None = None
    warmup_frames: int = 8
    intrinsic_K: np.ndarray | None = None
    T_world_from_optical: np.ndarray | None = None
    T_link6_from_optical: np.ndarray | None = None
    orbbec_sdk_root: str | None = None
    orbbec_bridge_so: str | None = None

    @classmethod
    def from_dict(cls, raw: Mapping[str, Any]) -> CameraSpec:
        def _mat(key: str, shape: tuple[int, int]) -> np.ndarray | None:
            val = raw.get(key)
            if val is None:
                return None
            arr = np.asarray(val, dtype=np.float64)
            if arr.shape != shape:
                raise ValueError(f"Camera {raw.get('name')!r} {key} must have shape {shape}, got {arr.shape}")
            return arr

        return cls(
            name=str(raw["name"]),
            backend=raw.get("backend", "realsense"),
            role=raw.get("role", "scene"),
            parent_arm=raw.get("parent_arm"),
            serial_number=raw.get("serial_number"),
            device_index=int(raw.get("device_index", 0)),
            width=int(raw.get("width", 640)),
            height=int(raw.get("height", 480)),
            fps=int(raw.get("fps", 30)),
            enable_depth=bool(raw.get("enable_depth", True)),
            depth_width=int(raw["depth_width"]) if raw.get("depth_width") is not None else None,
            depth_height=int(raw["depth_height"]) if raw.get("depth_height") is not None else None,
            warmup_frames=int(raw.get("warmup_frames", 8)),
            intrinsic_K=_mat("intrinsic_K", (3, 3)),
            T_world_from_optical=_mat("T_world_from_optical", (4, 4)),
            T_link6_from_optical=_mat("T_link6_from_optical", (4, 4)),
            orbbec_sdk_root=raw.get("orbbec_sdk_root"),
            orbbec_bridge_so=raw.get("orbbec_bridge_so"),
        )


@dataclass(frozen=True)
class CameraFrame:
    """One captured RGB / RGB-D frame with camera intrinsics and optional world/wrist extrinsics."""

    name: str
    role: str
    rgb: np.ndarray  # uint8 (H, W, 3) RGB
    depth_m: np.ndarray | None  # float32 (H, W) meters (0.0 for invalid pixels)
    intrinsic_K: np.ndarray | None  # float64 (3, 3)
    T_world_from_optical: np.ndarray | None  # float64 (4, 4)
    T_link6_from_optical: np.ndarray | None  # float64 (4, 4)
    timestamp_s: float

    @property
    def depth_mm_u16(self) -> np.ndarray | None:
        if self.depth_m is None:
            return None
        return np.clip(np.round(self.depth_m * 1000.0), 0, 65535).astype(np.uint16)

    def with_world_pose(self, t_world_from_optical: np.ndarray) -> CameraFrame:
        return CameraFrame(
            name=self.name,
            role=self.role,
            rgb=self.rgb,
            depth_m=self.depth_m,
            intrinsic_K=self.intrinsic_K,
            T_world_from_optical=t_world_from_optical,
            T_link6_from_optical=self.T_link6_from_optical,
            timestamp_s=self.timestamp_s,
        )


class _RealSenseReader:
    def __init__(self, spec: CameraSpec) -> None:
        try:
            import pyrealsense2 as rs
        except ImportError as err:
            raise RuntimeError("RealSense backend requires `pip install pyrealsense2`") from err
        self._rs = rs
        self.spec = spec
        self._pipe = rs.pipeline()
        cfg = rs.config()
        if spec.serial_number:
            cfg.enable_device(str(spec.serial_number))
        cfg.enable_stream(rs.stream.color, spec.width, spec.height, rs.format.rgb8, spec.fps)
        if spec.enable_depth:
            dw = spec.depth_width or spec.width
            dh = spec.depth_height or spec.height
            cfg.enable_stream(rs.stream.depth, dw, dh, rs.format.z16, spec.fps)
        prof = self._pipe.start(cfg)
        self._align = rs.align(rs.stream.color) if spec.enable_depth else None
        self._depth_scale = (
            float(prof.get_device().first_depth_sensor().get_depth_scale()) if spec.enable_depth else 0.001
        )
        c_intr = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self._K = (
            spec.intrinsic_K.copy()
            if spec.intrinsic_K is not None
            else np.array(
                [[float(c_intr.fx), 0.0, float(c_intr.ppx)], [0.0, float(c_intr.fy), float(c_intr.ppy)], [0.0, 0.0, 1.0]],
                dtype=np.float64,
            )
        )
        for _ in range(max(1, spec.warmup_frames)):
            self._pipe.wait_for_frames(3000)

    def read(self) -> CameraFrame:
        frames = self._pipe.wait_for_frames(2500)
        if self._align is not None:
            frames = self._align.process(frames)
        cf = frames.get_color_frame()
        if not cf:
            raise RuntimeError(f"Missing RealSense color frame on {self.spec.name!r}")
        rgb = np.ascontiguousarray(np.asanyarray(cf.get_data()), dtype=np.uint8)
        depth_m = None
        if self.spec.enable_depth:
            df = frames.get_depth_frame()
            if not df:
                raise RuntimeError(f"Missing RealSense depth frame on {self.spec.name!r}")
            raw = np.asanyarray(df.get_data()).astype(np.float32) * np.float32(self._depth_scale)
            depth_m = np.where((raw > 0.0) & np.isfinite(raw), raw, 0.0).astype(np.float32)
        return CameraFrame(
            name=self.spec.name,
            role=self.spec.role,
            rgb=rgb,
            depth_m=depth_m,
            intrinsic_K=self._K.copy(),
            T_world_from_optical=None if self.spec.T_world_from_optical is None else self.spec.T_world_from_optical.copy(),
            T_link6_from_optical=None if self.spec.T_link6_from_optical is None else self.spec.T_link6_from_optical.copy(),
            timestamp_s=time.time(),
        )

    def close(self) -> None:
        self._pipe.stop()


@lru_cache(maxsize=4)
def _load_orbbec_bridge(so_path: str) -> ct.CDLL:
    lib = ct.CDLL(so_path)
    lib.dabai_open.argtypes = [ct.c_char_p, ct.c_char_p, *([ct.c_int] * 5), ct.c_char_p, ct.c_size_t]
    lib.dabai_open.restype = ct.c_void_p
    lib.dabai_close.argtypes = [ct.c_void_p]
    lib.dabai_close.restype = None
    lib.dabai_calibration.argtypes = [ct.c_void_p, ct.POINTER(ct.c_double), ct.c_char_p, ct.c_size_t]
    lib.dabai_calibration.restype = ct.c_int
    lib.dabai_read.argtypes = [
        ct.c_void_p,
        ct.c_uint,
        ct.c_double,
        ct.c_void_p,
        ct.c_size_t,
        ct.c_void_p,
        ct.POINTER(ct.c_double),
        ct.c_char_p,
        ct.c_size_t,
    ]
    lib.dabai_read.restype = ct.c_int
    return lib


class _OrbbecDabaiReader:
    """Orbbec DaBai DC1 rectified RGB-D reader backed by ``orbbec_bridge.so``."""

    def __init__(self, spec: CameraSpec) -> None:
        self.spec = spec
        default_so = Path(__file__).resolve().parent / "_native" / "orbbec_bridge.so"
        so_file = Path(spec.orbbec_bridge_so) if spec.orbbec_bridge_so else default_so
        if not so_file.is_file():
            raise RuntimeError(
                f"Orbbec bridge library not found at {so_file}; run `./build_orbbec_bridge.sh` with ORBBEC_SDK_V1_ROOT set"
            )
        sdk_root_str = spec.orbbec_sdk_root or os.environ.get("ORBBEC_SDK_V1_ROOT", "")
        if not sdk_root_str:
            raise RuntimeError("Set `orbbec_sdk_root` in CameraSpec or `ORBBEC_SDK_V1_ROOT` in environment for DaBai DC1")
        sdk_cfg = Path(sdk_root_str) / "config" / "OrbbecSDKConfig_v1.0.xml"
        if not sdk_cfg.is_file():
            raise RuntimeError(f"Missing Orbbec SDK XML config: {sdk_cfg}")

        self._lib = _load_orbbec_bridge(str(so_file.resolve()))
        dw = (spec.depth_width or 640) if spec.enable_depth else 0
        dh = (spec.depth_height or 400) if spec.enable_depth else 0
        err = ct.create_string_buffer(1024)
        serial_bytes = (spec.serial_number or "").encode("utf-8")
        self._handle = self._lib.dabai_open(
            serial_bytes,
            os.fsencode(sdk_cfg),
            spec.width,
            spec.height,
            spec.fps,
            dw,
            dh,
            err,
            len(err),
        )
        if not self._handle:
            raise RuntimeError(f"Failed to open Orbbec DaBai DC1 ({spec.serial_number}): {err.value.decode(errors='replace')}")
        try:
            params = (ct.c_double * 12)()
            if self._lib.dabai_calibration(self._handle, params, err, len(err)) < 0:
                raise RuntimeError(f"Orbbec calibration read failed: {err.value.decode(errors='replace')}")
            fx, fy, cx, cy = params[:4]
            sdk_k = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
            dist = np.array(params[4:], dtype=np.float64)
            self._K = spec.intrinsic_K.copy() if spec.intrinsic_K is not None else sdk_k
            cv2 = _require_cv2()
            self._cv2 = cv2
            self._maps = cv2.initUndistortRectifyMap(sdk_k, dist, None, sdk_k, (spec.width, spec.height), cv2.CV_16SC2)
            self._depth_map = (
                cv2.convertMaps(*self._maps, cv2.CV_16SC2, nninterpolation=True)[0] if spec.enable_depth else None
            )
            self._jpg_buf = np.empty(spec.width * spec.height * 3, dtype=np.uint8)
            self._last_color_ms: float = 0.0
            # DaBai DC1 needs one initial warmup read (up to 8s) on startup.
            self._read_once(timeout_ms=8000, after_ms=0.0)
        except BaseException:
            self.close()
            raise

    def _read_once(self, *, timeout_ms: int = 3000, after_ms: float | None = None) -> CameraFrame:
        if not self._handle:
            raise RuntimeError("Orbbec DaBai DC1 handle is closed")
        if after_ms is None:
            after_ms = self._last_color_ms + 0.5
        err = ct.create_string_buffer(1024)
        stamps = (ct.c_double * 2)()
        depth_raw = np.empty((self.spec.height, self.spec.width), dtype=np.float32) if self.spec.enable_depth else None
        deadline = time.monotonic() + timeout_ms / 1000.0
        while time.monotonic() < deadline:
            rem_ms = max(1, int((deadline - time.monotonic()) * 1000.0))
            sz = self._lib.dabai_read(
                self._handle,
                rem_ms,
                after_ms,
                self._jpg_buf.ctypes.data,
                self._jpg_buf.size,
                None if depth_raw is None else depth_raw.ctypes.data,
                stamps,
                err,
                len(err),
            )
            if sz < 0:
                raise RuntimeError(f"Orbbec DaBai read error: {err.value.decode(errors='replace')}")
            if sz == 0:
                break
            if self.spec.enable_depth and abs(stamps[0] - stamps[1]) > 50.0:
                continue
            cv2 = self._cv2
            bgr = cv2.imdecode(self._jpg_buf[:sz], cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
            if bgr is None or bgr.shape != (self.spec.height, self.spec.width, 3):
                continue
            rgb = np.ascontiguousarray(
                cv2.cvtColor(cv2.remap(bgr, *self._maps, cv2.INTER_LINEAR), cv2.COLOR_BGR2RGB),
                dtype=np.uint8,
            )
            depth_m = None
            if depth_raw is not None and self._depth_map is not None:
                remapped = cv2.remap(depth_raw, self._depth_map, None, cv2.INTER_NEAREST)
                depth_m = np.where((remapped > 0.0) & np.isfinite(remapped), remapped, 0.0).astype(np.float32)
            self._last_color_ms = float(stamps[0])
            return CameraFrame(
                name=self.spec.name,
                role=self.spec.role,
                rgb=rgb,
                depth_m=depth_m,
                intrinsic_K=self._K.copy(),
                T_world_from_optical=None if self.spec.T_world_from_optical is None else self.spec.T_world_from_optical.copy(),
                T_link6_from_optical=None if self.spec.T_link6_from_optical is None else self.spec.T_link6_from_optical.copy(),
                timestamp_s=time.time(),
            )
        raise RuntimeError(f"Timed out waiting for Orbbec DaBai DC1 frame on {self.spec.name!r}")

    def read(self) -> CameraFrame:
        return self._read_once(timeout_ms=3000)

    def close(self) -> None:
        if getattr(self, "_handle", None):
            self._lib.dabai_close(self._handle)
            self._handle = None


class _OpenCVReader:
    def __init__(self, spec: CameraSpec) -> None:
        if spec.enable_depth:
            raise ValueError(f"OpenCV UVC camera {spec.name!r} supports RGB only (set enable_depth=False)")
        cv2 = _require_cv2()
        self._cv2 = cv2
        self.spec = spec
        self._cap = cv2.VideoCapture(spec.device_index)
        if not self._cap.isOpened():
            raise RuntimeError(f"Failed to open OpenCV camera index {spec.device_index}")
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, spec.width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, spec.height)
        self._cap.set(cv2.CAP_PROP_FPS, spec.fps)

    def read(self) -> CameraFrame:
        cv2 = self._cv2
        ok, bgr = self._cap.read()
        if not ok or bgr is None:
            raise RuntimeError(f"Failed reading OpenCV frame on {self.spec.name!r}")
        rgb = np.ascontiguousarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), dtype=np.uint8)
        return CameraFrame(
            name=self.spec.name,
            role=self.spec.role,
            rgb=rgb,
            depth_m=None,
            intrinsic_K=None if self.spec.intrinsic_K is None else self.spec.intrinsic_K.copy(),
            T_world_from_optical=None if self.spec.T_world_from_optical is None else self.spec.T_world_from_optical.copy(),
            T_link6_from_optical=None if self.spec.T_link6_from_optical is None else self.spec.T_link6_from_optical.copy(),
            timestamp_s=time.time(),
        )

    def close(self) -> None:
        self._cap.release()


class CameraRig:
    """Thread-safe multi-view RGB-D camera rig supporting RealSense, Orbbec DaBai DC1, and UVC."""

    def __init__(self, specs: Sequence[CameraSpec]) -> None:
        names = [s.name for s in specs]
        if len(names) != len(set(names)):
            raise ValueError(f"Duplicate camera names in CameraRig: {names}")
        self.specs = {s.name: s for s in specs}
        self._readers: dict[str, Any] = {}
        self._lock = threading.Lock()
        try:
            for s in specs:
                if s.backend == "realsense":
                    self._readers[s.name] = _RealSenseReader(s)
                elif s.backend == "orbbec_dabai":
                    self._readers[s.name] = _OrbbecDabaiReader(s)
                elif s.backend == "opencv":
                    self._readers[s.name] = _OpenCVReader(s)
                else:
                    raise ValueError(f"Unsupported camera backend: {s.backend!r}")
        except BaseException:
            self.close()
            raise

    @property
    def camera_names(self) -> tuple[str, ...]:
        return tuple(self.specs.keys())

    def capture(self, names: Sequence[str] | None = None) -> dict[str, CameraFrame]:
        """Capture one frame from each requested camera (defaults to all configured cameras)."""
        selected = list(self.specs.keys()) if names is None else list(names)
        unknown = set(selected) - set(self._readers.keys())
        if unknown:
            raise KeyError(f"Unknown camera(s): {sorted(unknown)}")
        with self._lock:
            return {name: self._readers[name].read() for name in selected}

    def close(self) -> None:
        with self._lock:
            for reader in reversed(list(self._readers.values())):
                try:
                    reader.close()
                except Exception:
                    pass
            self._readers.clear()

    def __enter__(self) -> CameraRig:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

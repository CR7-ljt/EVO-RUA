"""Thin System 0 SocketCAN + SDK MotionDriver for AgileX Piper arms.

Separates read-only feedback from physical actuation:
- When ``allow_motion=False`` (e.g. ``--probe``), only passive SocketCAN frames
  ``0x2A1``..``0x2A8`` are read via standard-library ``socket.PF_CAN``: no SDK
  controller is constructed, no CAN frames are transmitted, and controller modes
  are never modified.
- When ``allow_motion=True`` (``--enable-motion``), lazy vendor SDK writers
  (``piper_sdk`` or ``pyAgxArm``) stream validated joint waypoints and parallel
  gripper openings while checking controller health, joint bounds, gripper stall,
  and position-holding safe stop (``hold_or_stop``).
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
import math
import re
import socket
import struct
import threading
import time
from typing import Any, Literal, Protocol

from pydantic import BaseModel, ConfigDict, Field, model_validator

from evoab.embody.piper.curobo_config import PIPER_CABLE_JOINT_LIMITS_RAD, PIPER_JOINT_NAMES, piper_arm_joints
from evoab.embody.runtime import (
    ArmSample,
    ArmTopology,
    ControllerHealth,
    DispatchRefused,
    DriverPathCommand,
    DriverReceipt,
    DriverStepCommand,
    RobotSample,
    RobotTopology,
    Workspace,
)
from evoab.envs.protocol.contracts import ArmControlCapabilities, FiniteFloat

# AgileX Piper CAN v1 feedback frame IDs (protocol reference: agilexrobotics/pyAgxArm).
FEEDBACK_CAN_IDS: tuple[int, ...] = tuple(range(0x2A1, 0x2A9))
_CAN_FRAME = struct.Struct("=IB3x8s")
_CAN_FILTER = struct.Struct("=II")
_STANDARD_DATA_MASK = 0xC00007FF
_MILLIDEGREE_TO_RAD = math.pi / 180_000.0
_RAD_TO_MILLIDEGREE = 180_000.0 / math.pi

_DEFAULT_LIMITS_LIST: tuple[tuple[float, float], ...] = tuple(
    PIPER_CABLE_JOINT_LIMITS_RAD[name] for name in PIPER_JOINT_NAMES
)


@dataclass(frozen=True)
class PiperChannelFeedback:
    """Decoded coherent feedback snapshot for one AgileX Piper CAN channel."""

    joints_rad: tuple[float, float, float, float, float, float]
    gripper_width_m: float
    gripper_force_n: float
    can_control: bool
    joint_mode: bool
    fault: bool
    fault_detail: str | None
    motion_status_code: int
    received_at: float
    receive_skew_s: float


class PiperFeedbackReader(Protocol):
    """Read-only CAN feedback source for one Piper arm."""

    def read(self) -> PiperChannelFeedback: ...
    def close(self) -> None: ...


class PiperCommandWriter(Protocol):
    """Actuation sink for one commissioned Piper arm (only instantiated when allow_motion=True)."""

    def send_joints_and_gripper(
        self,
        joints_rad: Sequence[float],
        *,
        opening_m: float | None,
        effort_n: float,
        speed_percent: int,
    ) -> None: ...
    def hold_joints(self, joints_rad: Sequence[float], *, speed_percent: int) -> None: ...
    def close(self) -> None: ...


def decode_piper_can_fragments(fragments: Mapping[int, tuple[float, bytes]]) -> PiperChannelFeedback:
    """Decode one complete set of Piper feedback frames ``0x2A1``..``0x2A8``."""
    missing = [hex(cid) for cid in FEEDBACK_CAN_IDS if cid not in fragments]
    if missing:
        raise RuntimeError(f"Incomplete Piper CAN feedback; missing IDs: {', '.join(missing)}")

    stamps = [stamp for cid in FEEDBACK_CAN_IDS for stamp, _ in (fragments[cid],)]
    skew_s = max(stamps) - min(stamps)

    def _pair(cid: int) -> tuple[int, int]:
        return struct.unpack(">ii", fragments[cid][1])

    raw_joints = [val * _MILLIDEGREE_TO_RAD for cid in (0x2A5, 0x2A6, 0x2A7) for val in _pair(cid)]
    grip_val, grip_force_mn, _grip_status, grip_mode = struct.unpack(">ihBB", fragments[0x2A8][1])
    if grip_mode == 0:
        width_m = grip_val * 1e-6
    elif grip_mode == 1:
        width_m = max(0.0, grip_val * _MILLIDEGREE_TO_RAD * 0.05)
    else:
        raise RuntimeError(f"Unsupported Piper gripper feedback mode {grip_mode}")

    status = fragments[0x2A1][1]
    can_control = status[0] == 1
    joint_mode = status[2] == 1
    arm_err = status[1]
    drv_err = status[6:8]
    has_fault = arm_err != 0 or drv_err != b"\x00\x00"
    fault_detail = (
        f"arm_status=0x{arm_err:02x},driver_fault=0x{drv_err.hex()}"
        if has_fault
        else None
    )
    return PiperChannelFeedback(
        joints_rad=(
            float(raw_joints[0]),
            float(raw_joints[1]),
            float(raw_joints[2]),
            float(raw_joints[3]),
            float(raw_joints[4]),
            float(raw_joints[5]),
        ),
        gripper_width_m=float(width_m),
        gripper_force_n=float(grip_force_mn * 1e-3),
        can_control=can_control,
        joint_mode=joint_mode,
        fault=has_fault,
        fault_detail=fault_detail,
        motion_status_code=int(status[4]),
        received_at=time.time(),
        receive_skew_s=float(skew_s),
    )


class PassiveSocketCanReader:
    """Receive-only Linux SocketCAN reader for ``0x2A1``..``0x2A8`` (zero frame transmission)."""

    def __init__(
        self,
        interface: str,
        *,
        max_age_s: float = 0.2,
        max_skew_s: float = 0.05,
        startup_timeout_s: float = 1.0,
    ) -> None:
        if not re.fullmatch(r"[A-Za-z0-9_.-]{1,15}", interface):
            raise ValueError(f"Invalid Linux CAN interface name: {interface!r}")
        if not hasattr(socket, "PF_CAN"):
            raise RuntimeError("PassiveSocketCanReader requires Linux SocketCAN (socket.PF_CAN)")
        self.interface = interface
        self.max_age_s = float(max_age_s)
        self.max_skew_s = float(max_skew_s)
        self._fragments: dict[int, tuple[float, bytes]] = {}
        self._wall_time: float = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            filters = b"".join(_CAN_FILTER.pack(cid, _STANDARD_DATA_MASK) for cid in FEEDBACK_CAN_IDS)
            self._bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
            self._bus.bind((interface,))
            self._bus.settimeout(0.05)
        except BaseException:
            self._bus.close()
            raise
        self._thread = threading.Thread(
            target=self._loop,
            daemon=True,
            name=f"piper-passive-can-{interface}",
        )
        self._thread.start()
        self._wait_initial(startup_timeout_s)

    def _wait_initial(self, timeout_s: float) -> None:
        deadline = time.monotonic() + max(0.05, timeout_s)
        last_err: Exception | None = None
        while time.monotonic() < deadline:
            try:
                self.read()
                return
            except RuntimeError as err:
                last_err = err
                time.sleep(0.01)
        self.close()
        raise RuntimeError(f"Timed out waiting for Piper CAN feedback on {self.interface}: {last_err}")

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                raw = self._bus.recv(_CAN_FRAME.size)
            except TimeoutError:
                continue
            except OSError:
                return
            if len(raw) != _CAN_FRAME.size:
                continue
            cid, dlc, payload = _CAN_FRAME.unpack(raw)
            if cid not in FEEDBACK_CAN_IDS or dlc != 8:
                continue
            mono = time.monotonic()
            wall = time.time()
            with self._lock:
                self._fragments[cid] = (mono, payload)
                self._wall_time = wall

    def read(self) -> PiperChannelFeedback:
        now_mono = time.monotonic()
        with self._lock:
            snap = dict(self._fragments)
            wall = self._wall_time
        missing = [hex(cid) for cid in FEEDBACK_CAN_IDS if cid not in snap]
        if missing:
            raise RuntimeError(f"Incomplete CAN feedback on {self.interface}; missing {', '.join(missing)}")
        ages = [now_mono - stamp for stamp, _ in snap.values()]
        if max(ages) > self.max_age_s:
            raise RuntimeError(f"Stale CAN feedback on {self.interface} (max_age={max(ages):.3f}s > {self.max_age_s:.3f}s)")
        stamps = [stamp for stamp, _ in snap.values()]
        skew = max(stamps) - min(stamps)
        if skew > self.max_skew_s:
            raise RuntimeError(f"Incoherent CAN feedback on {self.interface} (skew={skew:.3f}s > {self.max_skew_s:.3f}s)")
        fb = decode_piper_can_fragments(snap)
        return PiperChannelFeedback(
            joints_rad=fb.joints_rad,
            gripper_width_m=fb.gripper_width_m,
            gripper_force_n=fb.gripper_force_n,
            can_control=fb.can_control,
            joint_mode=fb.joint_mode,
            fault=fb.fault,
            fault_detail=fb.fault_detail,
            motion_status_code=fb.motion_status_code,
            received_at=wall,
            receive_skew_s=skew,
        )

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._bus.close()


class _PiperSdkV2Writer:
    """Lazy ``piper_sdk.C_PiperInterface_V2`` command writer for commissioned CAN buses."""

    def __init__(self, interface: str) -> None:
        try:
            from piper_sdk import C_PiperInterface_V2
        except ImportError as error:
            raise RuntimeError(
                "Piper motion execution with sdk_backend='piper_sdk' requires piper_sdk installed on the robot host"
            ) from error
        self._piper = C_PiperInterface_V2(interface)
        self._piper.ConnectPort()
        self._lock = threading.Lock()

    def send_joints_and_gripper(
        self,
        joints_rad: Sequence[float],
        *,
        opening_m: float | None,
        effort_n: float,
        speed_percent: int,
    ) -> None:
        mdeg = [int(round(float(q) * _RAD_TO_MILLIDEGREE)) for q in joints_rad]
        with self._lock:
            self._piper.MotionCtrl_2(0x01, 0x01, int(speed_percent), 0x00)
            self._piper.JointCtrl(*mdeg)
            if opening_m is not None:
                width_um = max(0, int(round(float(opening_m) * 1_000_000.0)))
                effort_mn = max(100, int(round(float(effort_n) * 1000.0)))
                self._piper.GripperCtrl(width_um, effort_mn, 0x01, 0)

    def hold_joints(self, joints_rad: Sequence[float], *, speed_percent: int) -> None:
        mdeg = [int(round(float(q) * _RAD_TO_MILLIDEGREE)) for q in joints_rad]
        with self._lock:
            self._piper.MotionCtrl_2(0x01, 0x01, int(speed_percent), 0x00)
            self._piper.JointCtrl(*mdeg)

    def close(self) -> None:
        disconnect = getattr(self._piper, "DisconnectPort", None)
        if callable(disconnect):
            disconnect()


class _PyAgxArmWriter:
    """Lazy ``pyAgxArm`` command writer (never auto-enables or changes torque mode)."""

    def __init__(self, interface: str, joint_limits_rad: Sequence[tuple[float, float]]) -> None:
        try:
            from pyAgxArm import AgxArmFactory, create_agx_arm_config
        except ImportError as error:
            raise RuntimeError(
                "Piper motion execution with sdk_backend='pyagxarm' requires pyAgxArm installed on the robot host"
            ) from error
        sdk_limits = {f"joint{i}": [float(lo), float(hi)] for i, (lo, hi) in enumerate(joint_limits_rad, 1)}
        cfg = create_agx_arm_config(
            robot="piper_x",
            channel=interface,
            interface="socketcan",
            joint_limits=sdk_limits,
        )
        self._arm = AgxArmFactory.create_arm(cfg)
        self._lock = threading.Lock()
        try:
            self._arm.set_auto_set_motion_mode_enabled(False)
            self._arm.set_joint_limits_enabled(True)
            self._arm.connect()
            self._gripper = self._arm.init_effector("agx_gripper")
        except BaseException:
            self._arm.disconnect()
            raise

    def send_joints_and_gripper(
        self,
        joints_rad: Sequence[float],
        *,
        opening_m: float | None,
        effort_n: float,
        speed_percent: int,
    ) -> None:
        del speed_percent
        with self._lock:
            self._arm.move_j([float(q) for q in joints_rad])
            if self._arm.has_comm_error():
                raise RuntimeError("pyAgxArm CAN joint write reported communication error")
            if opening_m is not None:
                self._gripper.move_gripper_m(value=float(opening_m), force=float(effort_n))
                if self._arm.has_comm_error():
                    raise RuntimeError("pyAgxArm CAN gripper write reported communication error")

    def hold_joints(self, joints_rad: Sequence[float], *, speed_percent: int) -> None:
        del speed_percent
        with self._lock:
            self._arm.move_j([float(q) for q in joints_rad])
            if self._arm.has_comm_error():
                raise RuntimeError("pyAgxArm position-hold write reported communication error")

    def close(self) -> None:
        self._arm.disconnect()


class PiperArmChannelConfig(BaseModel):
    """Per-arm CAN channel, calibration offsets, and safety bounds for AgileX Piper."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    interface: str = Field(pattern=r"^[A-Za-z0-9_.-]{1,15}$")
    joint_prefix: str | None = None
    joint_limits_rad: list[tuple[FiniteFloat, FiniteFloat]] = Field(
        default_factory=lambda: [(round(lo, 6), round(hi, 6)) for lo, hi in _DEFAULT_LIMITS_LIST],
        min_length=6,
        max_length=6,
    )
    kinematic_joint_offsets_rad: tuple[
        FiniteFloat,
        FiniteFloat,
        FiniteFloat,
        FiniteFloat,
        FiniteFloat,
        FiniteFloat,
    ] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    gripper_closed_m: FiniteFloat = Field(default=0.0, ge=0.0)
    gripper_open_m: FiniteFloat = Field(default=0.070, gt=0.0, le=0.12)
    gripper_effort_n: FiniteFloat = Field(default=1.0, gt=0.0, le=5.0)

    @model_validator(mode="after")
    def _validate_channel(self):
        if self.gripper_open_m <= self.gripper_closed_m:
            raise ValueError("gripper_open_m must be greater than gripper_closed_m")
        for idx, (lo, hi) in enumerate(self.joint_limits_rad, 1):
            if lo >= hi:
                raise ValueError(f"joint{idx} lower limit ({lo}) must be < upper limit ({hi})")
        return self


class PiperCanConfig(BaseModel):
    """System 0 driver configuration for single-arm or dual-arm AgileX Piper setups."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    channels: dict[str, PiperArmChannelConfig] = Field(min_length=1)
    control_frame: str = Field(default="world_base_link", min_length=1)
    motion_execution: Literal["stepwise", "wholepath"] = "wholepath"
    sdk_backend: Literal["piper_sdk", "pyagxarm"] = "piper_sdk"
    speed_percent: int = Field(default=20, ge=1, le=100)
    control_frequency_hz: FiniteFloat = Field(default=25.0, gt=1.0, le=200.0)
    max_episode_steps: int = Field(default=400, ge=1)
    feedback_max_age_s: FiniteFloat = Field(default=0.2, gt=0.01, le=5.0)
    feedback_max_skew_s: FiniteFloat = Field(default=0.05, gt=0.002, le=1.0)
    startup_timeout_s: FiniteFloat = Field(default=1.0, gt=0.05, le=10.0)
    path_waypoint_period_s: FiniteFloat = Field(default=0.04, ge=0.002, le=0.5)
    settle_timeout_s: FiniteFloat = Field(default=1.5, gt=0.05, le=15.0)
    poll_interval_s: FiniteFloat = Field(default=0.01, gt=0.001, le=0.2)
    settle_joint_tolerance_rad: FiniteFloat = Field(default=0.02, gt=0.0005, le=0.2)
    max_joint_step_rad: FiniteFloat = Field(default=0.10, gt=0.005, le=1.0)
    max_step_m: FiniteFloat = Field(default=0.02, gt=0.002, le=0.10)
    max_step_rad: FiniteFloat = Field(default=0.15, gt=0.01, le=1.0)
    max_gripper_step_fraction: FiniteFloat = Field(default=0.20, gt=0.02, le=1.0)
    gripper_stall_window_s: FiniteFloat = Field(default=0.20, gt=0.02, le=2.0)
    normalized_opening_tolerance: FiniteFloat = Field(default=0.06, gt=0.005, le=0.3)
    rotation_radius_m: FiniteFloat = Field(default=0.135, gt=0.0)
    workspace: dict[str, Workspace] = Field(default_factory=dict)

    @model_validator(mode="after")
    def _validate_config(self):
        ifaces = [ch.interface for ch in self.channels.values()]
        if len(set(ifaces)) != len(ifaces):
            raise ValueError(f"Duplicate CAN interface across Piper arms: {ifaces}")
        if not set(self.workspace) <= set(self.channels):
            raise ValueError(f"Workspace keys {sorted(self.workspace)} must be a subset of {sorted(self.channels)}")
        return self


class PiperCanDriver:
    """Uniform System 0 ``MotionDriver`` for single- or dual-arm AgileX Piper over SocketCAN."""

    def __init__(
        self,
        config: PiperCanConfig,
        *,
        allow_motion: bool = False,
        reader_factory: Callable[[str, PiperArmChannelConfig], PiperFeedbackReader] | None = None,
        writer_factory: Callable[[str, PiperArmChannelConfig], PiperCommandWriter] | None = None,
    ) -> None:
        self.config = config
        self.allow_motion = allow_motion
        self.sides = tuple(config.channels.keys())
        self._readers: dict[str, PiperFeedbackReader] = {}
        self._writers: dict[str, PiperCommandWriter] = {}
        self._lock = threading.Lock()
        try:
            for side, ch in config.channels.items():
                if reader_factory is not None:
                    self._readers[side] = reader_factory(side, ch)
                else:
                    self._readers[side] = PassiveSocketCanReader(
                        ch.interface,
                        max_age_s=config.feedback_max_age_s,
                        max_skew_s=config.feedback_max_skew_s,
                        startup_timeout_s=config.startup_timeout_s,
                    )
            if allow_motion:
                for side, ch in config.channels.items():
                    if writer_factory is not None:
                        self._writers[side] = writer_factory(side, ch)
                    elif config.sdk_backend == "piper_sdk":
                        self._writers[side] = _PiperSdkV2Writer(ch.interface)
                    else:
                        self._writers[side] = _PyAgxArmWriter(ch.interface, ch.joint_limits_rad)
        except BaseException:
            self.close()
            raise

    def _arm_joint_names(self, side: str) -> list[str]:
        ch = self.config.channels[side]
        if ch.joint_prefix is not None:
            return piper_arm_joints(ch.joint_prefix)
        if len(self.sides) > 1:
            return piper_arm_joints(f"{side}_")
        return piper_arm_joints("")

    def describe(self) -> RobotTopology:
        opening_models = {
            side: {
                "kind": "affine_pad_gap_v1",
                "closed_command": 0.0,
                "command_offset_m": float(ch.gripper_closed_m),
                "command_scale_m": float(ch.gripper_open_m - ch.gripper_closed_m),
                "min_opening_m": float(ch.gripper_closed_m),
                "max_opening_m": float(ch.gripper_open_m),
            }
            for side, ch in self.config.channels.items()
        }
        return RobotTopology(
            arms=[
                ArmTopology(
                    name=side,
                    control_frame=self.config.control_frame,
                    grasp_site_description="Parallel-jaw fingertip midpoint (+0.135 m along link6 +Z)",
                    rotation_radius_m=self.config.rotation_radius_m,
                    joint_names=self._arm_joint_names(side),
                    joint_tracking_tolerance_rad=self.config.settle_joint_tolerance_rad,
                    control=ArmControlCapabilities(commands=["joints", "pose"]),
                    pose_native=False,
                )
                for side in self.sides
            ],
            control_frequency_hz=self.config.control_frequency_hz,
            max_episode_steps=self.config.max_episode_steps,
            physical_hardware=True,
            motion_execution=self.config.motion_execution,
            max_step_m=self.config.max_step_m if self.config.motion_execution == "stepwise" else None,
            max_step_rad=self.config.max_step_rad if self.config.motion_execution == "stepwise" else None,
            max_joint_step_rad=self.config.max_joint_step_rad,
            motion_parameters={
                "max_step_m": float(self.config.max_step_m),
                "position_tolerance_m": 0.005,
                "orientation_tolerance_rad": 0.05,
            },
            metadata={
                "normalized_opening_tolerance": float(self.config.normalized_opening_tolerance),
                "gripper_opening_models": opening_models,
            },
        )

    def _opening_to_width_m(self, side: str, normalized: float) -> float:
        ch = self.config.channels[side]
        clamped = min(1.0, max(0.0, float(normalized)))
        return float(ch.gripper_closed_m + clamped * (ch.gripper_open_m - ch.gripper_closed_m))

    def _width_m_to_opening(self, side: str, width_m: float) -> float:
        ch = self.config.channels[side]
        span = float(ch.gripper_open_m - ch.gripper_closed_m)
        return min(1.0, max(0.0, (float(width_m) - float(ch.gripper_closed_m)) / span))

    def read_state(self, *, fresh: bool = False) -> RobotSample:
        del fresh
        arms: dict[str, ArmSample] = {}
        faults: list[str] = []
        details: dict[str, Any] = {}
        timestamps: list[float] = []

        for side, reader in self._readers.items():
            ch = self.config.channels[side]
            fb = reader.read()
            joints = [
                float(q + offset)
                for q, offset in zip(fb.joints_rad, ch.kinematic_joint_offsets_rad)
            ]
            opening = self._width_m_to_opening(side, fb.gripper_width_m)
            timestamps.append(fb.received_at)
            if fb.fault:
                faults.append(f"{side}: {fb.fault_detail or 'controller fault'}")
            elif self.allow_motion and (not fb.can_control or not fb.joint_mode):
                faults.append(
                    f"{side}: CAN joint control mode not commissioned "
                    f"(can_control={fb.can_control}, joint_mode={fb.joint_mode})"
                )
            details[side] = {
                "interface": ch.interface,
                "can_control": fb.can_control,
                "joint_mode": fb.joint_mode,
                "motion_status_code": fb.motion_status_code,
                "receive_skew_s": round(fb.receive_skew_s, 6),
            }
            arms[side] = ArmSample(
                joints=joints,
                gripper=opening,
                gripper_measured=True,
                metadata={
                    "gripper_opening_m": round(fb.gripper_width_m, 6),
                    "gripper_force_n": round(fb.gripper_force_n, 4),
                },
            )

        ready = len(faults) == 0
        return RobotSample(
            arms=arms,
            measured_at=min(timestamps) if timestamps else time.time(),
            health=ControllerHealth(
                ready=ready,
                fault="; ".join(faults) if faults else None,
                details=details,
            ),
        )

    def _preflight_waypoint(self, step: DriverStepCommand) -> dict[str, tuple[list[float], float | None]]:
        if not self.allow_motion or not self._writers:
            raise DispatchRefused("PiperCanDriver was started in read-only mode without --enable-motion")
        converted: dict[str, tuple[list[float], float | None]] = {}
        for side in self.sides:
            target = step.arms[side]
            if target.joints is None or len(target.joints) != 6:
                raise DispatchRefused(f"Arm {side!r} requires 6 joint targets")
            ch = self.config.channels[side]
            raw_motor_joints: list[float] = []
            for idx, (model_q, offset, (lo, hi)) in enumerate(
                zip(target.joints, ch.kinematic_joint_offsets_rad, ch.joint_limits_rad),
                1,
            ):
                if not math.isfinite(float(model_q)):
                    raise DispatchRefused(f"Arm {side!r} joint{idx} target is non-finite")
                if float(model_q) < float(lo) - 1e-6 or float(model_q) > float(hi) + 1e-6:
                    raise DispatchRefused(
                        f"Arm {side!r} joint{idx} target {float(model_q):.4f} rad exceeds configured bounds [{lo:.4f}, {hi:.4f}]"
                    )
                raw_motor_joints.append(float(model_q) - float(offset))
            opening_m = self._opening_to_width_m(side, target.gripper) if target.send_gripper else None
            converted[side] = (raw_motor_joints, opening_m)
        return converted

    def execute_step(self, command: DriverStepCommand) -> DriverReceipt:
        return self.execute_path(
            DriverPathCommand(
                waypoints=[command],
                dt_s=1.0 / float(self.config.control_frequency_hz),
            )
        )

    def execute_path(self, command: DriverPathCommand) -> DriverReceipt:
        with self._lock:
            preflighted = [self._preflight_waypoint(wp) for wp in command.waypoints]
            initial = self.read_state(fresh=True)
            if not initial.health.ready:
                raise DispatchRefused(initial.health.fault or "Piper controller is not ready for motion")

            period_s = float(command.dt_s if command.dt_s is not None else self.config.path_waypoint_period_s)
            dispatched_any = False
            executed_steps = 0

            # Expand pure stationary gripper ramps into bounded steps so gripper stall detection can stop cleanly.
            final_wp = command.waypoints[-1]
            all_held = len(command.waypoints) == 1 and all(arm.held for arm in final_wp.arms.values())
            gripper_changed_sides = [
                side
                for side, arm in final_wp.arms.items()
                if arm.send_gripper and abs(float(arm.gripper) - float(initial.arms[side].gripper)) > 1e-3
            ]

            try:
                if all_held and gripper_changed_sides:
                    return self._execute_stationary_gripper(initial, final_wp, preflighted[0], period_s)

                for wp_idx, (wp_cmd, hw_targets) in enumerate(zip(command.waypoints, preflighted)):
                    sample_now = self.read_state(fresh=True)
                    if not sample_now.health.ready:
                        if not dispatched_any:
                            raise DispatchRefused(sample_now.health.fault or "Controller fault before dispatch")
                        stopped = self._hold_unlocked()
                        return DriverReceipt(
                            dispatched=True,
                            accepted=False,
                            sample=self._safe_read_sample(sample_now),
                            stop_confirmed=stopped,
                            execution_outcome="partial",
                            requires_operator_recovery=True,
                            diagnostics={"failed_waypoint": wp_idx, "executed_steps": max(1, executed_steps)},
                            error=sample_now.health.fault or "Piper controller faulted mid-trajectory",
                        )

                    for side in self.sides:
                        raw_q, opening_m = hw_targets[side]
                        ch = self.config.channels[side]
                        dispatched_any = True
                        self._writers[side].send_joints_and_gripper(
                            raw_q,
                            opening_m=opening_m,
                            effort_n=float(ch.gripper_effort_n),
                            speed_percent=self.config.speed_percent,
                        )
                    executed_steps += 1
                    if wp_idx + 1 < len(preflighted):
                        time.sleep(period_s)

                # Wait for joints to settle within tracking tolerance (or settle_timeout_s).
                final_model_q = {
                    side: [float(v) for v in final_wp.arms[side].joints]
                    for side in self.sides
                    if final_wp.arms[side].joints is not None
                }
                deadline = time.monotonic() + float(self.config.settle_timeout_s)
                post_sample = self.read_state(fresh=True)
                while time.monotonic() < deadline:
                    post_sample = self.read_state(fresh=True)
                    if not post_sample.health.ready:
                        stopped = self._hold_unlocked()
                        return DriverReceipt(
                            dispatched=True,
                            accepted=False,
                            sample=post_sample,
                            stop_confirmed=stopped,
                            execution_outcome="partial",
                            requires_operator_recovery=True,
                            diagnostics={"executed_steps": max(1, executed_steps)},
                            error=post_sample.health.fault or "Piper controller faulted while settling",
                        )
                    if all(
                        max(abs(a - b) for a, b in zip(post_sample.arms[side].joints, target_q))
                        <= float(self.config.settle_joint_tolerance_rad)
                        for side, target_q in final_model_q.items()
                    ):
                        break
                    time.sleep(float(self.config.poll_interval_s))

                return DriverReceipt(
                    dispatched=True,
                    accepted=True,
                    sample=post_sample,
                    stop_confirmed=True,
                    diagnostics={"executed_steps": max(1, executed_steps), "steps": max(1, executed_steps)},
                )
            except DispatchRefused:
                raise
            except Exception as error:
                if not dispatched_any:
                    raise DispatchRefused(str(error)) from error
                stopped = self._hold_unlocked()
                return DriverReceipt(
                    dispatched=True,
                    accepted=False,
                    sample=self._safe_read_sample(initial),
                    stop_confirmed=stopped,
                    execution_outcome="unknown",
                    requires_operator_recovery=True,
                    diagnostics={"executed_steps": max(1, executed_steps)},
                    error=str(error),
                )

    def _execute_stationary_gripper(
        self,
        initial: RobotSample,
        final_wp: DriverStepCommand,
        hw_targets: dict[str, tuple[list[float], float | None]],
        period_s: float,
    ) -> DriverReceipt:
        start_openings = {side: float(initial.arms[side].gripper) for side in self.sides}
        goal_openings = {side: float(final_wp.arms[side].gripper) for side in self.sides}
        max_delta = max(abs(goal_openings[s] - start_openings[s]) for s in self.sides)
        ramp_steps = max(1, math.ceil(max_delta / float(self.config.max_gripper_step_fraction)))

        dispatched_any = False
        executed_steps = 0
        opening_statuses: dict[str, str] = {}
        last_progress_at = {side: time.monotonic() for side in self.sides}
        best_err = {side: abs(goal_openings[side] - start_openings[side]) for side in self.sides}

        for step_idx in range(1, ramp_steps + 1):
            alpha = step_idx / ramp_steps
            for side in self.sides:
                raw_q, _ = hw_targets[side]
                ch = self.config.channels[side]
                arm_cmd = final_wp.arms[side]
                if arm_cmd.send_gripper:
                    interp_norm = start_openings[side] + (goal_openings[side] - start_openings[side]) * alpha
                    opening_m = self._opening_to_width_m(side, interp_norm)
                else:
                    opening_m = None
                dispatched_any = True
                self._writers[side].send_joints_and_gripper(
                    raw_q,
                    opening_m=opening_m,
                    effort_n=float(ch.gripper_effort_n),
                    speed_percent=self.config.speed_percent,
                )
            executed_steps += 1
            if step_idx < ramp_steps:
                time.sleep(period_s)

        # Monitor gripper settle or object contact stall.
        deadline = time.monotonic() + float(self.config.settle_timeout_s)
        post_sample = self.read_state(fresh=True)
        active_sides = [s for s in self.sides if final_wp.arms[s].send_gripper]
        while time.monotonic() < deadline and active_sides:
            post_sample = self.read_state(fresh=True)
            if not post_sample.health.ready:
                stopped = self._hold_unlocked()
                return DriverReceipt(
                    dispatched=dispatched_any,
                    accepted=False,
                    sample=post_sample,
                    stop_confirmed=stopped,
                    execution_outcome="partial",
                    requires_operator_recovery=True,
                    diagnostics={"executed_steps": max(1, executed_steps)},
                    error=post_sample.health.fault or "Piper controller faulted during gripper actuation",
                )
            now = time.monotonic()
            done_all = True
            for side in active_sides:
                if side in opening_statuses:
                    continue
                err = abs(float(post_sample.arms[side].gripper) - goal_openings[side])
                if err <= float(self.config.normalized_opening_tolerance):
                    opening_statuses[side] = "reached"
                    continue
                if err < best_err[side] - 0.01:
                    best_err[side] = err
                    last_progress_at[side] = now
                if now - last_progress_at[side] >= float(self.config.gripper_stall_window_s):
                    opening_statuses[side] = "stalled"
                    continue
                done_all = False
            if done_all:
                break
            time.sleep(float(self.config.poll_interval_s))
            executed_steps += 1

        return DriverReceipt(
            dispatched=True,
            accepted=True,
            sample=post_sample,
            stop_confirmed=True,
            diagnostics={
                "executed_steps": max(1, executed_steps),
                "steps": max(1, executed_steps),
                **({"opening_statuses": opening_statuses} if opening_statuses else {}),
            },
        )

    def _safe_read_sample(self, fallback: RobotSample) -> RobotSample:
        try:
            return self.read_state(fresh=True)
        except Exception:  # noqa: BLE001 - preserve last valid sample when bus drops
            return fallback

    def _hold_unlocked(self) -> bool:
        if not self.allow_motion or not self._writers:
            return True
        ok_all = True
        for side, writer in self._writers.items():
            try:
                fb = self._readers[side].read()
                if fb.fault or not fb.can_control or not fb.joint_mode:
                    ok_all = False
                    continue
                writer.hold_joints(fb.joints_rad, speed_percent=self.config.speed_percent)
            except Exception:  # noqa: BLE001 - continue stopping remaining arms
                ok_all = False
        return ok_all

    def hold_or_stop(self) -> bool:
        with self._lock:
            return self._hold_unlocked()

    def close(self) -> None:
        with self._lock:
            for writer in self._writers.values():
                try:
                    writer.close()
                except Exception:  # noqa: BLE001 - ensure all CAN writers close
                    pass
            self._writers.clear()
            for reader in self._readers.values():
                try:
                    reader.close()
                except Exception:  # noqa: BLE001 - ensure all CAN sockets close
                    pass
            self._readers.clear()

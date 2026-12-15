"""SocketCAN discovery, zero-TX passive telemetry reader, and commissioned Piper SDK writer."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import glob
import math
from pathlib import Path
import re
import socket
import struct
import threading
import time

FEEDBACK_CAN_IDS: tuple[int, ...] = tuple(range(0x2A1, 0x2A9))
LOW_SPEED_MOTOR_IDS: tuple[int, ...] = tuple(range(0x261, 0x267))
ALL_PASSIVE_IDS: tuple[int, ...] = FEEDBACK_CAN_IDS + LOW_SPEED_MOTOR_IDS

_CAN_FRAME = struct.Struct("=IB3x8s")
_CAN_FILTER = struct.Struct("=II")
_STANDARD_DATA_MASK = 0xC00007FF
_MILLIDEGREE_TO_RAD = math.pi / 180_000.0
_RAD_TO_MILLIDEGREE = 180_000.0 / math.pi

CTRL_MODE_NAMES: dict[int, str] = {
    0x00: "STANDBY",
    0x01: "CAN_CTRL",
    0x02: "TEACHING_MODE",
    0x03: "ETHERNET_CTRL",
    0x04: "WIFI_CTRL",
    0x07: "OFFLINE_TRAJ",
}


@dataclass(frozen=True)
class MotorDriverStatus:
    """Low-speed FOC motor driver health decoded from ``0x261``..``0x266``."""

    voltage_v: float
    motor_temp_c: int
    foc_status_byte: int
    driver_enabled: bool
    bus_current_a: float


@dataclass(frozen=True)
class PiperBusSnapshot:
    """Coherent 200 Hz feedback snapshot decoded from passive SocketCAN frames."""

    interface: str
    joints_rad: tuple[float, float, float, float, float, float]
    joints_deg: tuple[float, float, float, float, float, float]
    gripper_width_m: float
    gripper_force_n: float
    gripper_enabled: bool
    ctrl_mode_code: int
    ctrl_mode_name: str
    can_control: bool
    joint_mode: bool
    teach_status_code: int
    motion_status_code: int
    fault: bool
    fault_detail: str | None
    motors: tuple[MotorDriverStatus, ...] | None
    received_at: float
    receive_skew_s: float


def discover_usb_can_interfaces() -> dict[str, str]:
    """Return ``{usb_serial_number: can_interface_name}`` for all active Linux USB-CAN adapters."""
    mapping: dict[str, str] = {}
    for serial_file in sorted(glob.glob("/sys/class/net/can*/device/../serial")):
        path = Path(serial_file)
        if not path.is_file():
            continue
        serial = path.read_text(encoding="utf-8", errors="ignore").strip()
        parts = path.parts
        if "net" in parts:
            iface = parts[parts.index("net") + 1]
            if serial:
                mapping[serial] = iface
    return mapping


def resolve_arm_can_interfaces(
    arm_interfaces_or_serials: Mapping[str, str],
) -> dict[str, str]:
    """Resolve each arm side to a Linux ``canX`` interface by either explicit ``canX`` name or USB serial."""
    by_serial = discover_usb_can_interfaces()
    resolved: dict[str, str] = {}
    for side, spec in arm_interfaces_or_serials.items():
        token = spec.strip()
        if Path(f"/sys/class/net/{token}").exists():
            resolved[side] = token
        elif token in by_serial:
            resolved[side] = by_serial[token]
        else:
            raise RuntimeError(
                f"Could not resolve CAN interface for arm {side!r} ({token!r}); "
                f"discovered USB-CAN serials: {by_serial}"
            )
    if len(set(resolved.values())) != len(resolved):
        raise ValueError(f"Duplicate CAN interface resolved across arms: {resolved}")
    return resolved


class PassiveCanReader:
    """Zero-transmission Linux SocketCAN listener for AgileX Piper feedback frames."""

    def __init__(
        self,
        interface: str,
        *,
        max_age_s: float = 0.25,
        max_skew_s: float = 0.05,
        startup_timeout_s: float = 1.0,
    ) -> None:
        if not re.fullmatch(r"[A-Za-z0-9_.-]{1,15}", interface):
            raise ValueError(f"Invalid Linux CAN interface name: {interface!r}")
        if not hasattr(socket, "PF_CAN"):
            raise RuntimeError("PassiveCanReader requires Linux SocketCAN (socket.PF_CAN)")
        self.interface = interface
        self.max_age_s = float(max_age_s)
        self.max_skew_s = float(max_skew_s)
        self._fragments: dict[int, tuple[float, bytes]] = {}
        self._motor_fragments: dict[int, bytes] = {}
        self._wall_time = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            filters = b"".join(_CAN_FILTER.pack(cid, _STANDARD_DATA_MASK) for cid in ALL_PASSIVE_IDS)
            self._bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
            self._bus.bind((interface,))
            self._bus.settimeout(0.05)
        except BaseException:
            self._bus.close()
            raise
        self._thread = threading.Thread(target=self._loop, daemon=True, name=f"piper-can-rx-{interface}")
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
            if dlc != 8:
                continue
            mono = time.monotonic()
            wall = time.time()
            with self._lock:
                if cid in FEEDBACK_CAN_IDS:
                    self._fragments[cid] = (mono, payload)
                    self._wall_time = wall
                elif cid in LOW_SPEED_MOTOR_IDS:
                    self._motor_fragments[cid] = payload

    def read(self) -> PiperBusSnapshot:
        now_mono = time.monotonic()
        with self._lock:
            snap = dict(self._fragments)
            motors_raw = dict(self._motor_fragments)
            wall = self._wall_time
        missing = [hex(cid) for cid in FEEDBACK_CAN_IDS if cid not in snap]
        if missing:
            raise RuntimeError(f"Incomplete CAN feedback on {self.interface}; missing {', '.join(missing)}")
        ages = [now_mono - stamp for stamp, _ in snap.values()]
        if max(ages) > self.max_age_s:
            raise RuntimeError(f"Stale CAN feedback on {self.interface} (max_age={max(ages):.3f}s)")
        stamps = [stamp for stamp, _ in snap.values()]
        skew = max(stamps) - min(stamps)
        if skew > self.max_skew_s:
            raise RuntimeError(f"Incoherent CAN feedback on {self.interface} (skew={skew:.3f}s)")

        def _pair(cid: int) -> tuple[int, int]:
            return struct.unpack(">ii", snap[cid][1])

        mdeg = [val for cid in (0x2A5, 0x2A6, 0x2A7) for val in _pair(cid)]
        joints_rad = tuple(float(v * _MILLIDEGREE_TO_RAD) for v in mdeg)
        joints_deg = tuple(float(v * 1e-3) for v in mdeg)

        grip_val, grip_force_mn, grip_status, grip_mode = struct.unpack(">ihBB", snap[0x2A8][1])
        width_m = grip_val * 1e-6 if grip_mode == 0 else max(0.0, grip_val * _MILLIDEGREE_TO_RAD * 0.05)

        st = snap[0x2A1][1]
        ctrl_code = int(st[0])
        arm_err = int(st[1])
        mode_fb = int(st[2])
        teach_stat = int(st[3])
        motion_stat = int(st[4])
        drv_err = st[6:8]
        has_fault = arm_err != 0 or drv_err != b"\x00\x00"
        fault_detail = f"arm_status=0x{arm_err:02x},driver_fault=0x{drv_err.hex()}" if has_fault else None

        motors: tuple[MotorDriverStatus, ...] | None = None
        if all(cid in motors_raw for cid in LOW_SPEED_MOTOR_IDS):
            parsed = []
            for cid in LOW_SPEED_MOTOR_IDS:
                p = motors_raw[cid]
                vol_v = struct.unpack(">H", p[0:2])[0] * 0.1
                mot_c = struct.unpack(">b", p[4:5])[0]
                foc_b = int(p[5])
                curr_a = struct.unpack(">H", p[6:8])[0] * 0.001
                parsed.append(
                    MotorDriverStatus(
                        voltage_v=round(float(vol_v), 2),
                        motor_temp_c=int(mot_c),
                        foc_status_byte=foc_b,
                        driver_enabled=bool(foc_b & 0x40),
                        bus_current_a=round(float(curr_a), 3),
                    )
                )
            motors = tuple(parsed)

        return PiperBusSnapshot(
            interface=self.interface,
            joints_rad=joints_rad,  # type: ignore[arg-type]
            joints_deg=joints_deg,  # type: ignore[arg-type]
            gripper_width_m=float(width_m),
            gripper_force_n=float(grip_force_mn * 1e-3),
            gripper_enabled=bool(grip_status & 0x40),
            ctrl_mode_code=ctrl_code,
            ctrl_mode_name=CTRL_MODE_NAMES.get(ctrl_code, f"UNKNOWN_0x{ctrl_code:02x}"),
            can_control=(ctrl_code == 0x01),
            joint_mode=(mode_fb == 0x01),
            teach_status_code=teach_stat,
            motion_status_code=motion_stat,
            fault=has_fault,
            fault_detail=fault_detail,
            motors=motors,
            received_at=wall,
            receive_skew_s=float(skew),
        )

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._bus.close()


class PiperSdkActuator:
    """Lazy ``piper_sdk.C_PiperInterface_V2`` actuator with zero-jump CAN mode commissioning."""

    def __init__(self, interface: str) -> None:
        try:
            from piper_sdk import C_PiperInterface_V2
        except ImportError as err:
            raise RuntimeError("Actuation requires `pip install piper_sdk python-can`") from err
        self.interface = interface
        self._piper = C_PiperInterface_V2(interface)
        self._piper.ConnectPort()
        self._lock = threading.Lock()
        time.sleep(0.25)

    def ensure_can_control(self, current_joints_rad: Sequence[float], *, speed_pct: int = 15) -> None:
        """Transition ``TEACHING_MODE (0x02)`` or ``STANDBY (0x00)`` into ``CAN_CTRL (0x01, MOVE_J)`` with 0.000 deg jump."""
        mdeg = [int(round(float(q) * _RAD_TO_MILLIDEGREE)) for q in current_joints_rad]
        spd = max(1, min(100, int(speed_pct)))
        with self._lock:
            st = self._piper.GetArmStatus().arm_status
            if int(st.ctrl_mode) == 2:
                # Step 1: Exit teach mode cleanly to STANDBY (0x00) without replaying any recorded teach trajectory.
                self._piper.MotionCtrl_1(0x02, 0x00, 0x00)
                time.sleep(0.35)
            for _ in range(15):
                st = self._piper.GetArmStatus().arm_status
                if int(st.ctrl_mode) == 1 and int(st.mode_feed) == 1:
                    self._piper.MotionCtrl_2(0x01, 0x01, spd, 0x00)
                    self._piper.JointCtrl(*mdeg)
                    time.sleep(0.35)
                    if int(self._piper.GetArmStatus().arm_status.ctrl_mode) == 1:
                        return
                self._piper.EnableArm(7)
                time.sleep(0.15)
                self._piper.MotionCtrl_2(0x01, 0x01, spd, 0x00)
                self._piper.JointCtrl(*mdeg)
                time.sleep(0.25)
            raise RuntimeError(
                f"Failed to latch CAN_CTRL (0x01) on {self.interface} "
                f"(ctrl_mode={self._piper.GetArmStatus().arm_status.ctrl_mode})"
            )

    def send_joints_and_gripper(
        self,
        joints_rad: Sequence[float],
        *,
        gripper_opening_m: float | None = None,
        gripper_effort_n: float = 1.2,
        speed_pct: int = 15,
    ) -> None:
        mdeg = [int(round(float(q) * _RAD_TO_MILLIDEGREE)) for q in joints_rad]
        spd = max(1, min(100, int(speed_pct)))
        with self._lock:
            self._piper.MotionCtrl_2(0x01, 0x01, spd, 0x00)
            self._piper.JointCtrl(*mdeg)
            if gripper_opening_m is not None:
                width_um = max(0, min(80_000, int(round(float(gripper_opening_m) * 1_000_000.0))))
                effort_mn = max(100, min(5000, int(round(float(gripper_effort_n) * 1000.0))))
                self._piper.GripperCtrl(width_um, effort_mn, 0x01, 0)

    def set_gripper_only(self, opening_m: float, *, effort_n: float = 1.2) -> None:
        width_um = max(0, min(80_000, int(round(float(opening_m) * 1_000_000.0))))
        effort_mn = max(100, min(5000, int(round(float(effort_n) * 1000.0))))
        with self._lock:
            self._piper.GripperCtrl(width_um, effort_mn, 0x01, 0)

    def close(self) -> None:
        disc = getattr(self._piper, "DisconnectPort", None)
        if callable(disc):
            disc()

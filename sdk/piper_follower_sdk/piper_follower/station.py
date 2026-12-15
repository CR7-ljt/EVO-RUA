"""High-level standalone API for single-arm or dual-arm AgileX Piper follower stations."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import json
import math
from pathlib import Path
import time
from typing import Any

import numpy as np

from .cameras import CameraFrame, CameraRig, CameraSpec
from .can_bus import PassiveCanReader, PiperBusSnapshot, PiperSdkActuator, resolve_arm_can_interfaces
from .kinematics import DEFAULT_CABLE_JOINT_LIMITS_DEG, DEFAULT_TCP_OFFSET_Z_M, PiperKinematics
from .safety import CapsuleObstacle, PiperSafetyGuard, SafetyReport, WorkspaceBox


@dataclass(frozen=True)
class ArmSpec:
    """Configuration for one AgileX Piper follower arm."""

    name: str
    can_interface_or_serial: str
    T_world_from_base: np.ndarray
    tcp_offset_z_m: float = DEFAULT_TCP_OFFSET_Z_M
    gripper_max_m: float = 0.070
    default_gripper_effort_n: float = 1.2


@dataclass(frozen=True)
class ArmState:
    """Measured kinematic & controller snapshot of one Piper follower arm."""

    name: str
    interface: str
    joints_rad: tuple[float, float, float, float, float, float]
    joints_deg: tuple[float, float, float, float, float, float]
    tcp_pose6_world: tuple[float, float, float, float, float, float]  # (x, y, z, roll, pitch, yaw) in m, rad
    flange_pose6_world: tuple[float, float, float, float, float, float]
    T_world_tcp: np.ndarray
    T_world_link6: np.ndarray
    gripper_width_m: float
    gripper_force_n: float
    ctrl_mode: str
    can_control: bool
    joint_mode: bool
    fault: bool
    fault_detail: str | None
    bus: PiperBusSnapshot


@dataclass(frozen=True)
class StationObservation:
    """Synchronized multi-arm kinematic state and multi-view RGB-D camera frames."""

    arms: dict[str, ArmState]
    cameras: dict[str, CameraFrame]
    safety: SafetyReport
    timestamp_s: float


class PiperStation:
    """Standalone controller & RGB-D vision reader for single or dual AgileX Piper follower arms.

    By default ``read_only=True`` opens only passive SocketCAN sockets (transmitting zero CAN frames)
    and configured cameras. Pass ``read_only=False`` to enable ``enable_can_control()``,
    ``move_joints()``, ``move_pose()``, ``stream_joints()``, ``set_gripper()``, and ``hold()``.
    """

    def __init__(
        self,
        arms: Sequence[ArmSpec],
        *,
        cameras: Sequence[CameraSpec] = (),
        read_only: bool = True,
        enable_cameras: bool = True,
        max_speed_pct: int = 20,
        joint_limits_deg: Sequence[tuple[float, float]] = DEFAULT_CABLE_JOINT_LIMITS_DEG,
        table_z_world_m: float | None = -0.023,
        workspace: WorkspaceBox | None = WorkspaceBox(),
        obstacles: Sequence[CapsuleObstacle] = (),
    ) -> None:
        if not arms:
            raise ValueError("PiperStation requires at least one ArmSpec")
        self.read_only = bool(read_only)
        self.max_speed_pct = max(1, min(100, int(max_speed_pct)))
        self.arm_specs = {a.name: a for a in arms}
        resolved_ifaces = resolve_arm_can_interfaces({a.name: a.can_interface_or_serial for a in arms})

        joint_limits_rad = [(math.radians(lo), math.radians(hi)) for lo, hi in joint_limits_deg]
        self.kinematics: dict[str, PiperKinematics] = {
            a.name: PiperKinematics(
                T_world_from_base=a.T_world_from_base,
                tcp_offset_z_m=a.tcp_offset_z_m,
                joint_limits_rad=joint_limits_rad,
            )
            for a in arms
        }
        self.safety_guard = PiperSafetyGuard(
            self.kinematics,
            joint_limits_deg=joint_limits_deg,
            table_z_world_m=table_z_world_m,
            workspace=workspace,
            obstacles=obstacles,
        )

        self._readers: dict[str, PassiveCanReader] = {}
        self._actuators: dict[str, PiperSdkActuator] = {}
        self.camera_rig: CameraRig | None = None
        self._camera_specs = {c.name: c for c in cameras}

        try:
            for side, iface in resolved_ifaces.items():
                self._readers[side] = PassiveCanReader(iface)
            if not self.read_only:
                for side, iface in resolved_ifaces.items():
                    self._actuators[side] = PiperSdkActuator(iface)
            if enable_cameras and cameras:
                self.camera_rig = CameraRig(cameras)
        except BaseException:
            self.close()
            raise

    @classmethod
    def from_json(
        cls,
        config_path: str | Path,
        *,
        read_only: bool = True,
        enable_cameras: bool = True,
    ) -> PiperStation:
        """Construct a ``PiperStation`` from a JSON station profile."""
        raw = json.loads(Path(config_path).read_text(encoding="utf-8"))
        arms = [
            ArmSpec(
                name=str(item["name"]),
                can_interface_or_serial=str(item["can"]),
                T_world_from_base=np.asarray(item.get("T_world_from_base", np.eye(4)), dtype=np.float64),
                tcp_offset_z_m=float(item.get("tcp_offset_z_m", DEFAULT_TCP_OFFSET_Z_M)),
                gripper_max_m=float(item.get("gripper_max_m", 0.070)),
                default_gripper_effort_n=float(item.get("default_gripper_effort_n", 1.2)),
            )
            for item in raw["arms"]
        ]
        cameras = [CameraSpec.from_dict(item) for item in raw.get("cameras", [])]
        safety_cfg = raw.get("safety", {})
        j_lim_raw = safety_cfg.get("joint_limits_deg")
        joint_limits_deg = (
            tuple((float(lo), float(hi)) for lo, hi in j_lim_raw)
            if j_lim_raw is not None
            else DEFAULT_CABLE_JOINT_LIMITS_DEG
        )
        ws_raw = safety_cfg.get("workspace_box_m")
        workspace = (
            WorkspaceBox(
                lower_m=tuple(float(v) for v in ws_raw["lower"]),  # type: ignore[arg-type]
                upper_m=tuple(float(v) for v in ws_raw["upper"]),  # type: ignore[arg-type]
            )
            if ws_raw is not None
            else WorkspaceBox()
        )
        obstacles = [
            CapsuleObstacle(
                name=str(ob["name"]),
                p0=tuple(float(v) for v in ob["p0"]),  # type: ignore[arg-type]
                p1=tuple(float(v) for v in ob["p1"]),  # type: ignore[arg-type]
                radius_m=float(ob["radius_m"]),
            )
            for ob in safety_cfg.get("obstacles", [])
        ]
        return cls(
            arms,
            cameras=cameras,
            read_only=read_only,
            enable_cameras=enable_cameras,
            max_speed_pct=int(safety_cfg.get("max_speed_pct", 20)),
            joint_limits_deg=joint_limits_deg,
            table_z_world_m=safety_cfg.get("table_z_world_m", -0.023),
            workspace=workspace,
            obstacles=obstacles,
        )

    @property
    def sides(self) -> tuple[str, ...]:
        return tuple(self.arm_specs.keys())

    # ------------------------------------------------------------------
    # State & Vision Reading APIs
    # ------------------------------------------------------------------

    def read_arms(self) -> dict[str, ArmState]:
        """Read current joint angles, world TCP/flange FK poses, gripper width/force, and health for all arms."""
        states: dict[str, ArmState] = {}
        for side, reader in self._readers.items():
            bus = reader.read()
            chain = self.kinematics[side].forward_chain(bus.joints_rad)
            states[side] = ArmState(
                name=side,
                interface=bus.interface,
                joints_rad=bus.joints_rad,
                joints_deg=bus.joints_deg,
                tcp_pose6_world=chain.tcp_pose6,
                flange_pose6_world=chain.flange_pose6,
                T_world_tcp=chain.T_world_tcp,
                T_world_link6=chain.T_world_links[5],
                gripper_width_m=bus.gripper_width_m,
                gripper_force_n=bus.gripper_force_n,
                ctrl_mode=bus.ctrl_mode_name,
                can_control=bus.can_control,
                joint_mode=bus.joint_mode,
                fault=bus.fault,
                fault_detail=bus.fault_detail,
                bus=bus,
            )
        return states

    def check_current_safety(self) -> SafetyReport:
        """Evaluate 3D capsule & joint/cable safety at the live measured robot state."""
        arms = self.read_arms()
        return self.safety_guard.check_state({s: st.joints_rad for s, st in arms.items()})

    def capture_cameras(self, names: Sequence[str] | None = None) -> dict[str, CameraFrame]:
        """Capture RGB / RGB-D frames from configured cameras (automatically resolving moving wrist extrinsics)."""
        if self.camera_rig is None:
            raise RuntimeError("No cameras were enabled on this PiperStation")
        raw_frames = self.camera_rig.capture(names)
        arms = self.read_arms()
        resolved: dict[str, CameraFrame] = {}
        for cam_name, frame in raw_frames.items():
            spec = self._camera_specs[cam_name]
            if (
                frame.T_world_from_optical is None
                and spec.parent_arm in arms
                and frame.T_link6_from_optical is not None
            ):
                t_world_opt = arms[spec.parent_arm].T_world_link6 @ frame.T_link6_from_optical
                resolved[cam_name] = frame.with_world_pose(t_world_opt)
            else:
                resolved[cam_name] = frame
        return resolved

    def capture_observation(self, camera_names: Sequence[str] | None = None) -> StationObservation:
        """Read a synchronized snapshot of all follower arms, safety clearance, and RGB-D cameras."""
        arms = self.read_arms()
        safety = self.safety_guard.check_state({s: st.joints_rad for s, st in arms.items()})
        cams: dict[str, CameraFrame] = {}
        if self.camera_rig is not None:
            raw_frames = self.camera_rig.capture(camera_names)
            for cam_name, frame in raw_frames.items():
                spec = self._camera_specs[cam_name]
                if (
                    frame.T_world_from_optical is None
                    and spec.parent_arm in arms
                    and frame.T_link6_from_optical is not None
                ):
                    cams[cam_name] = frame.with_world_pose(
                        arms[spec.parent_arm].T_world_link6 @ frame.T_link6_from_optical
                    )
                else:
                    cams[cam_name] = frame
        return StationObservation(arms=arms, cameras=cams, safety=safety, timestamp_s=time.time())

    # ------------------------------------------------------------------
    # Follower-Arm Actuation APIs (require read_only=False)
    # ------------------------------------------------------------------

    def _require_writable(self) -> None:
        if self.read_only or not self._actuators:
            raise RuntimeError("PiperStation was opened with read_only=True; pass read_only=False to actuate motors")

    def _check_ready_for_motion(self, arms: Mapping[str, ArmState]) -> None:
        for side, st in arms.items():
            if st.fault:
                raise RuntimeError(f"Arm {side!r} has active fault: {st.fault_detail}")
            if not st.can_control or not st.joint_mode:
                raise RuntimeError(
                    f"Arm {side!r} is in {st.ctrl_mode} (can_control={st.can_control}, joint_mode={st.joint_mode}); "
                    "call station.enable_can_control() first"
                )

    def enable_can_control(self, sides: Sequence[str] | None = None, *, speed_pct: int = 15) -> dict[str, ArmState]:
        """Safely switch specified follower arm(s) from TEACH/STANDBY to CAN_CTRL in-place with zero jump."""
        self._require_writable()
        spd = min(self.max_speed_pct, max(1, int(speed_pct)))
        current = self.read_arms()
        target_sides = list(self.sides) if sides is None else list(sides)
        for side in target_sides:
            if current[side].fault:
                raise RuntimeError(f"Cannot enable {side!r} while faulted: {current[side].fault_detail}")
            self._actuators[side].ensure_can_control(current[side].joints_rad, speed_pct=spd)
        return self.read_arms()

    def hold(self) -> dict[str, ArmState]:
        """Immediately command all commissioned follower arms to hold their current measured joint positions."""
        self._require_writable()
        current = self.read_arms()
        for side, st in current.items():
            if st.can_control and not st.fault:
                self._actuators[side].send_joints_and_gripper(st.joints_rad, speed_pct=10)
        return current

    def move_joints(
        self,
        targets: Mapping[str, Sequence[float]],
        *,
        unit: str = "rad",
        speed_pct: int = 15,
        duration_s: float = 1.8,
        control_hz: float = 40.0,
    ) -> dict[str, ArmState]:
        """Smoothly move one or both arms to target joint angles after 25-step 3D capsule safety verification."""
        self._require_writable()
        if unit not in ("rad", "deg"):
            raise ValueError("unit must be 'rad' or 'deg'")
        unknown = set(targets.keys()) - set(self.sides)
        if unknown:
            raise KeyError(f"Unknown arm side(s): {sorted(unknown)}")

        spd = min(self.max_speed_pct, max(1, int(speed_pct)))
        current = self.read_arms()
        self._check_ready_for_motion(current)

        start_q = {s: list(current[s].joints_rad) for s in self.sides}
        goal_q = dict(start_q)
        for side, vals in targets.items():
            if len(vals) != 6:
                raise ValueError(f"Arm {side!r} requires 6 joint angles, got {len(vals)}")
            goal_q[side] = [math.radians(float(v)) if unit == "deg" else float(v) for v in vals]

        # Preflight entire interpolated trajectory before sending a single CAN frame
        self.safety_guard.assert_trajectory_safe(start_q, goal_q, num_checks=25, label="move_joints")

        steps = max(15, int(round(max(0.2, float(duration_s)) * float(control_hz))))
        dt = max(0.2, float(duration_s)) / steps
        q0_np = {s: np.asarray(start_q[s], dtype=np.float64) for s in self.sides}
        q1_np = {s: np.asarray(goal_q[s], dtype=np.float64) for s in self.sides}

        for step_idx in range(1, steps + 1):
            live = self.read_arms()
            for side, st in live.items():
                if st.fault or not st.can_control:
                    self.hold()
                    raise RuntimeError(f"Aborted mid-move due to fault/mode drop on {side!r}: {st.fault_detail or st.ctrl_mode}")
            alpha = 0.5 * (1.0 - math.cos(math.pi * step_idx / steps))
            for side in self.sides:
                q_cmd = (q0_np[side] + alpha * (q1_np[side] - q0_np[side])).tolist()
                self._actuators[side].send_joints_and_gripper(q_cmd, speed_pct=spd)
            time.sleep(dt)

        time.sleep(0.15)
        return self.read_arms()

    def move_pose(
        self,
        target_poses_world: Mapping[str, Sequence[float] | np.ndarray],
        *,
        use_tcp: bool = True,
        speed_pct: int = 15,
        duration_s: float = 1.8,
        position_tol_m: float = 1e-3,
        orientation_tol_rad: float = 5e-3,
    ) -> dict[str, ArmState]:
        """Solve constrained world-frame 6-DoF IK, preflight 3D capsule safety, and execute smooth motion."""
        self._require_writable()
        unknown = set(target_poses_world.keys()) - set(self.sides)
        if unknown:
            raise KeyError(f"Unknown arm side(s): {sorted(unknown)}")

        current = self.read_arms()
        joint_targets: dict[str, Sequence[float]] = {}
        for side, target_pose in target_poses_world.items():
            ik = self.kinematics[side].solve_ik(
                target_pose,
                current[side].joints_rad,
                use_tcp=use_tcp,
                position_tol_m=position_tol_m,
                orientation_tol_rad=orientation_tol_rad,
            )
            if not ik.success:
                raise RuntimeError(
                    f"IK failed for {side!r}: pos_err={ik.position_error_m*1000:.2f} mm, "
                    f"rot_err={math.degrees(ik.orientation_error_rad):.2f} deg"
                )
            joint_targets[side] = ik.joints_rad

        return self.move_joints(joint_targets, unit="rad", speed_pct=speed_pct, duration_s=duration_s)

    def stream_joints(
        self,
        targets_rad: Mapping[str, Sequence[float]],
        *,
        grippers_m: Mapping[str, float] | None = None,
        speed_pct: int = 20,
        max_step_rad: float = 0.12,
    ) -> None:
        """Low-latency single-step follower command for real-time VLA / teleop control loops."""
        self._require_writable()
        spd = min(self.max_speed_pct, max(1, int(speed_pct)))
        current = self.read_arms()
        self._check_ready_for_motion(current)

        full_q = {s: list(current[s].joints_rad) for s in self.sides}
        for side, q_cmd in targets_rad.items():
            if len(q_cmd) != 6:
                raise ValueError(f"Arm {side!r} requires 6 joint angles in radians")
            delta = max(abs(float(b) - float(a)) for a, b in zip(current[side].joints_rad, q_cmd))
            if delta > max_step_rad:
                raise RuntimeError(
                    f"stream_joints step delta {math.degrees(delta):.2f} deg on {side!r} exceeds "
                    f"max_step_rad={math.degrees(max_step_rad):.2f} deg (use move_joints for large moves)"
                )
            full_q[side] = [float(v) for v in q_cmd]

        rep = self.safety_guard.check_state(full_q)
        if not rep.safe:
            raise RuntimeError(f"stream_joints blocked by safety guard: {rep.detail}")

        for side, q_cmd in targets_rad.items():
            g_m = None if grippers_m is None else grippers_m.get(side)
            self._actuators[side].send_joints_and_gripper(
                q_cmd,
                gripper_opening_m=g_m,
                gripper_effort_n=self.arm_specs[side].default_gripper_effort_n,
                speed_pct=spd,
            )

    def set_gripper(
        self,
        openings_m: Mapping[str, float],
        *,
        effort_n: float | None = None,
        settle_s: float = 0.30,
    ) -> dict[str, ArmState]:
        """Set parallel gripper pad opening in meters (``0.0`` closed .. ``0.070`` open) while holding arm poses."""
        self._require_writable()
        current = self.read_arms()
        for side, width_m in openings_m.items():
            if side not in self._actuators:
                raise KeyError(f"Unknown arm side: {side!r}")
            spec = self.arm_specs[side]
            clamped = max(0.0, min(spec.gripper_max_m, float(width_m)))
            eff = spec.default_gripper_effort_n if effort_n is None else float(effort_n)
            if current[side].can_control:
                self._actuators[side].send_joints_and_gripper(
                    current[side].joints_rad,
                    gripper_opening_m=clamped,
                    gripper_effort_n=eff,
                    speed_pct=12,
                )
            else:
                self._actuators[side].set_gripper_only(clamped, effort_n=eff)
        if settle_s > 0:
            time.sleep(float(settle_s))
        return self.read_arms()

    def open_gripper(self, side: str, *, effort_n: float | None = None) -> dict[str, ArmState]:
        return self.set_gripper({side: self.arm_specs[side].gripper_max_m}, effort_n=effort_n)

    def close_gripper(self, side: str, *, effort_n: float | None = None) -> dict[str, ArmState]:
        return self.set_gripper({side: 0.0}, effort_n=effort_n)

    def close(self) -> None:
        if self.camera_rig is not None:
            try:
                self.camera_rig.close()
            except Exception:
                pass
            self.camera_rig = None
        for act in list(self._actuators.values()):
            try:
                act.close()
            except Exception:
                pass
        self._actuators.clear()
        for rdr in list(self._readers.values()):
            try:
                rdr.close()
            except Exception:
                pass
        self._readers.clear()

    def __enter__(self) -> PiperStation:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

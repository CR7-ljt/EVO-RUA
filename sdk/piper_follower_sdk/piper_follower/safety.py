"""Pure-NumPy 3D capsule & cable safety guard for single-arm or dual-arm AgileX Piper stations."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import math

import numpy as np

from .kinematics import DEFAULT_CABLE_JOINT_LIMITS_DEG, PiperKinematics


class SafetyViolation(RuntimeError):
    """Raised before transmitting CAN frames when any joint, cable, inter-arm, or obstacle guard fails."""


@dataclass(frozen=True)
class CapsuleObstacle:
    """3D line-swept sphere obstacle ``[p0, p1]`` with ``radius_m`` in world coordinates."""

    name: str
    p0: tuple[float, float, float]
    p1: tuple[float, float, float]
    radius_m: float


@dataclass(frozen=True)
class WorkspaceBox:
    """Axis-aligned workspace envelope in world coordinates (meters)."""

    lower_m: tuple[float, float, float] = (-0.18, -0.25, -0.030)
    upper_m: tuple[float, float, float] = (0.48, 0.85, 0.68)


@dataclass(frozen=True)
class SafetyReport:
    """Outcome of a static state or multi-step trajectory safety verification."""

    safe: bool
    min_clearance_mm: float
    detail: str


def segment_segment_distance(a0: np.ndarray, a1: np.ndarray, b0: np.ndarray, b1: np.ndarray) -> float:
    """Exact minimum 3D Euclidean distance between closed line segments ``[a0, a1]`` and ``[b0, b1]``."""
    u = a1 - a0
    v = b1 - b0
    w = a0 - b0
    a = float(np.dot(u, u))
    b = float(np.dot(u, v))
    c = float(np.dot(v, v))
    d = float(np.dot(u, w))
    e = float(np.dot(v, w))
    denom = a * c - b * b
    if denom < 1e-12:
        sn, sd = 0.0, 1.0
        tn, td = e, c
    else:
        sn = b * e - c * d
        tn = a * e - b * d
        sd = td = denom
        if sn < 0.0:
            sn = 0.0
            tn = e
            td = c
        elif sn > sd:
            sn = sd
            tn = e + b
            td = c
    if tn < 0.0:
        tn = 0.0
        if -d < 0.0:
            sn = 0.0
        elif -d > a:
            sn = sd
        else:
            sn = -d
            sd = a
    elif tn > td:
        tn = td
        if (-d + b) < 0.0:
            sn = 0.0
        elif (-d + b) > a:
            sn = sd
        else:
            sn = -d + b
            sd = a
    sc = 0.0 if abs(sn) < 1e-12 else sn / sd
    tc = 0.0 if abs(tn) < 1e-12 else tn / td
    return float(np.linalg.norm(w + sc * u - tc * v))


class PiperSafetyGuard:
    """Pre-motion trajectory verifier protecting cables, wrist cameras, inter-arm clearance, and bench obstacles."""

    def __init__(
        self,
        kinematics_by_arm: Mapping[str, PiperKinematics],
        *,
        joint_limits_deg: Sequence[tuple[float, float]] = DEFAULT_CABLE_JOINT_LIMITS_DEG,
        table_z_world_m: float | None = -0.023,
        workspace: WorkspaceBox | None = WorkspaceBox(),
        obstacles: Sequence[CapsuleObstacle] = (),
        min_inter_arm_clearance_mm: float = 18.0,
        min_obstacle_clearance_mm: float = 20.0,
    ) -> None:
        self.kinematics = dict(kinematics_by_arm)
        self.joint_limits_deg = tuple((float(lo), float(hi)) for lo, hi in joint_limits_deg)
        self.table_z_world_m = table_z_world_m
        self.workspace = workspace
        self.obstacles = list(obstacles)
        self.min_inter_arm_clearance_mm = float(min_inter_arm_clearance_mm)
        self.min_obstacle_clearance_mm = float(min_obstacle_clearance_mm)

    def arm_capsules_world(self, side: str, joints_rad: Sequence[float]) -> list[tuple[str, np.ndarray, np.ndarray, float]]:
        """Compute 7 protective 3D capsules (forearm, wrist, wrist camera, cable harness, gripper, fingers) in world frame."""
        kin = self.kinematics[side]
        chain = kin.forward_chain(joints_rad)
        p3 = chain.T_world_links[2][:3, 3]
        p4 = chain.T_world_links[3][:3, 3]
        p5 = chain.T_world_links[4][:3, 3]
        m6 = chain.T_world_links[5]
        r6, p6 = m6[:3, :3], m6[:3, 3]

        def l6(local_xyz: Sequence[float]) -> np.ndarray:
            return p6 + r6 @ np.asarray(local_xyz, dtype=np.float64)

        return [
            ("forearm", p3, p4, 0.036),
            ("j4j5_drum", p4, p5, 0.046),
            ("wrist_cyl", p5, l6((0.0, 0.0, 0.055)), 0.038),
            ("wrist_cam", l6((-0.028, -0.062, 0.018)), l6((0.028, -0.062, 0.018)), 0.026),
            ("grip_rail", l6((-0.058, 0.0, 0.062)), l6((0.058, 0.0, 0.062)), 0.018),
            ("ext_cable", l6((0.035, -0.045, 0.010)), l6((0.048, -0.025, 0.055)), 0.022),
            ("fingers", l6((0.0, 0.0, 0.075)), l6((0.0, 0.0, kin.tcp_offset_z_m)), 0.016),
        ]

    def check_state(self, joints_by_arm_rad: Mapping[str, Sequence[float]]) -> SafetyReport:
        """Verify joint/cable bounds, table clearance, workspace bounds, obstacles, and inter-arm clearance."""
        worst_mm = 1e9
        worst_tag = "ok"
        capsules_by_arm: dict[str, list[tuple[str, np.ndarray, np.ndarray, float]]] = {}

        for side, q_rad in joints_by_arm_rad.items():
            q_deg = [math.degrees(float(v)) for v in q_rad]
            is_parked = abs(q_deg[1]) < 8.0 and abs(q_deg[2]) < 10.0
            for idx, (val_d, (lo_d, hi_d)) in enumerate(zip(q_deg, self.joint_limits_deg), 1):
                eff_lo, eff_hi = (lo_d - 2.0, hi_d + 2.0) if (is_parked and idx in (2, 3)) else (lo_d, hi_d)
                if val_d < eff_lo - 1e-6 or val_d > eff_hi + 1e-6:
                    return SafetyReport(
                        False,
                        -999.0,
                        f"{side} J{idx}={val_d:.2f} deg exceeds limit [{eff_lo:.1f}, {eff_hi:.1f}] deg",
                    )

            caps = self.arm_capsules_world(side, q_rad)
            capsules_by_arm[side] = caps

            if self.table_z_world_m is not None and not is_parked:
                chain = self.kinematics[side].forward_chain(q_rad)
                m6 = chain.T_world_links[5]
                r6, p6 = m6[:3, :3], m6[:3, 3]
                table_checks = (
                    ("wrist_cam", p6 + r6 @ np.array([0.0, -0.062, 0.018]), 0.026),
                    ("grip_rail_L", p6 + r6 @ np.array([-0.058, 0.0, 0.062]), 0.018),
                    ("grip_rail_R", p6 + r6 @ np.array([0.058, 0.0, 0.062]), 0.018),
                    ("ext_cable", p6 + r6 @ np.array([0.042, -0.035, 0.035]), 0.020),
                    ("fingertip", chain.T_world_tcp[:3, 3], -0.006),
                )
                for part, pt, margin_m in table_checks:
                    cl_mm = float(pt[2] - self.table_z_world_m - margin_m) * 1000.0
                    if cl_mm < 0.0:
                        return SafetyReport(False, cl_mm, f"{side}:{part} penetrates table clearance ({cl_mm:.1f} mm)")

            for cname, a0, a1, r_cap in caps:
                if self.workspace is not None and not is_parked:
                    lo_w, hi_w = self.workspace.lower_m, self.workspace.upper_m
                    for pt in (a0, a1):
                        if pt[0] > hi_w[0] or pt[0] < lo_w[0] or pt[1] < lo_w[1] or pt[1] > hi_w[1] or pt[2] + r_cap > hi_w[2]:
                            return SafetyReport(
                                False,
                                -50.0,
                                f"{side}:{cname} point {np.round(pt, 3).tolist()} outside workspace box",
                            )
                for ob in self.obstacles:
                    b0 = np.asarray(ob.p0, dtype=np.float64)
                    b1 = np.asarray(ob.p1, dtype=np.float64)
                    cl_mm = (segment_segment_distance(a0, a1, b0, b1) - (r_cap + ob.radius_m)) * 1000.0
                    if cl_mm < worst_mm:
                        worst_mm = cl_mm
                        worst_tag = f"{side}:{cname}<->{ob.name}"
                    if cl_mm < self.min_obstacle_clearance_mm:
                        return SafetyReport(
                            False,
                            cl_mm,
                            f"Obstacle clearance {cl_mm:.1f} mm < {self.min_obstacle_clearance_mm:.1f} mm ({side}:{cname}<->{ob.name})",
                        )

        sides = list(capsules_by_arm.keys())
        for i in range(len(sides)):
            for j in range(i + 1, len(sides)):
                s1, s2 = sides[i], sides[j]
                for n1, a0, a1, r1 in capsules_by_arm[s1]:
                    for n2, b0, b1, r2 in capsules_by_arm[s2]:
                        cl_mm = (segment_segment_distance(a0, a1, b0, b1) - (r1 + r2)) * 1000.0
                        if cl_mm < worst_mm:
                            worst_mm = cl_mm
                            worst_tag = f"{s1}:{n1}<->{s2}:{n2}"
                        if cl_mm < self.min_inter_arm_clearance_mm:
                            return SafetyReport(
                                False,
                                cl_mm,
                                f"Inter-arm clearance {cl_mm:.1f} mm < {self.min_inter_arm_clearance_mm:.1f} mm ({s1}:{n1}<->{s2}:{n2})",
                            )

        return SafetyReport(True, worst_mm, f"SAFE(min_clearance={worst_mm:.1f} mm @ {worst_tag})")

    def assert_trajectory_safe(
        self,
        start_joints_rad: Mapping[str, Sequence[float]],
        goal_joints_rad: Mapping[str, Sequence[float]],
        *,
        num_checks: int = 25,
        label: str = "move",
    ) -> SafetyReport:
        """Verify ``num_checks + 1`` cosine-interpolated states BEFORE dispatching any CAN command."""
        worst_mm = 1e9
        last_report = SafetyReport(True, worst_mm, "ok")
        sides = list(start_joints_rad.keys())
        q0 = {s: np.asarray(start_joints_rad[s], dtype=np.float64) for s in sides}
        q1 = {s: np.asarray(goal_joints_rad[s], dtype=np.float64) for s in sides}
        for idx in range(num_checks + 1):
            alpha = 0.5 * (1.0 - math.cos(math.pi * idx / max(1, num_checks)))
            interp = {s: (q0[s] + alpha * (q1[s] - q0[s])).tolist() for s in sides}
            rep = self.check_state(interp)
            if rep.min_clearance_mm < worst_mm:
                worst_mm = rep.min_clearance_mm
                last_report = rep
            if not rep.safe:
                raise SafetyViolation(f"[{label}] blocked at alpha={alpha:.2f}: {rep.detail}")
        return SafetyReport(True, worst_mm, last_report.detail)

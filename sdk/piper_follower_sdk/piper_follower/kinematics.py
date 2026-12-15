"""Pure-NumPy analytical forward kinematics and constrained 6-DoF IK for AgileX Piper arms.

Zero external kinematics or solver dependencies (no Pinocchio, SciPy, or GPU runtime required).
Matches the AgileX Piper / PiPER X 6-DoF URDF kinematic chain with configurable base mount
``T_world_from_base`` and fingertip grasp offset ``tcp_offset_z_m`` (default ``+0.135 m`` along ``link6`` ``+Z``).
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
import math

import numpy as np

DEFAULT_TCP_OFFSET_Z_M: float = 0.135

# Standard cable-safe joint limits in degrees (protects external 4-wire gripper cable & wrist USB camera,
# while allowing resting-cradle mechanical stop tolerances on J2 and J3).
DEFAULT_CABLE_JOINT_LIMITS_DEG: tuple[tuple[float, float], ...] = (
    (-140.0, 140.0),
    (-3.0, 170.0),
    (-160.0, 5.0),
    (-85.0, 85.0),
    (-68.0, 68.0),
    (-85.0, 85.0),
)

# Exact AgileX Piper 6-DoF URDF joint origins: ((x, y, z), (roll, pitch, yaw)); all axes are +Z (0, 0, 1).
_PIPER_URDF_ORIGINS: tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...] = (
    ((0.0, 0.0, 0.123), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (math.pi / 2.0, -0.13586, math.pi)),
    ((0.28503, 0.0, 0.0), (0.0, 0.0, 2.8377)),
    ((0.27264, 0.0, 0.0), (0.0, 0.0, 0.075129)),
    ((0.076857, 0.00062395, 0.0), (-math.pi / 2.0, 0.0, 0.0)),
    ((0.035, 0.0, 0.0), (math.pi / 2.0, 0.0, math.pi / 2.0)),
)


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Fixed-axis XYZ rotation matrix ``R = Rz(yaw) @ Ry(pitch) @ Rx(roll)``."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def matrix_to_rpy(rot: np.ndarray) -> tuple[float, float, float]:
    """Extract fixed-axis XYZ ``(roll, pitch, yaw)`` in radians from a 3x3 rotation matrix."""
    r = np.asarray(rot, dtype=np.float64)
    horiz = math.hypot(float(r[0, 0]), float(r[1, 0]))
    if horiz < 1e-12:
        roll = math.atan2(-float(r[1, 2]), float(r[1, 1]))
        yaw = 0.0
    else:
        roll = math.atan2(float(r[2, 1]), float(r[2, 2]))
        yaw = math.atan2(float(r[1, 0]), float(r[0, 0]))
    pitch = math.atan2(-float(r[2, 0]), horiz)
    return (roll, pitch, yaw)


def matrix_to_quaternion_wxyz(rot: np.ndarray) -> tuple[float, float, float, float]:
    """Convert a 3x3 rotation matrix into a normalized ``(w, x, y, z)`` quaternion."""
    r00, r01, r02 = float(rot[0, 0]), float(rot[0, 1]), float(rot[0, 2])
    r10, r11, r12 = float(rot[1, 0]), float(rot[1, 1]), float(rot[1, 2])
    r20, r21, r22 = float(rot[2, 0]), float(rot[2, 1]), float(rot[2, 2])
    tr = r00 + r11 + r22
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w, x, y, z = 0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s
    elif r00 > r11 and r00 > r22:
        s = math.sqrt(1.0 + r00 - r11 - r22) * 2.0
        w, x, y, z = (r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s
    elif r11 > r22:
        s = math.sqrt(1.0 + r11 - r00 - r22) * 2.0
        w, x, y, z = (r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s
    else:
        s = math.sqrt(1.0 + r22 - r00 - r11) * 2.0
        w, x, y, z = (r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    return (w / norm, x / norm, y / norm, z / norm)


def pose6_to_matrix(pose6: Sequence[float]) -> np.ndarray:
    """Convert ``[x, y, z, roll, pitch, yaw]`` (meters, radians) into a 4x4 homogeneous transform."""
    if len(pose6) != 6:
        raise ValueError(f"Expected 6-element [x, y, z, roll, pitch, yaw], got length {len(pose6)}")
    x, y, z, r, p, yw = (float(v) for v in pose6)
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = rpy_to_matrix(r, p, yw)
    mat[:3, 3] = (x, y, z)
    return mat


def matrix_to_pose6(transform: np.ndarray) -> tuple[float, float, float, float, float, float]:
    """Convert a 4x4 homogeneous transform into ``(x, y, z, roll, pitch, yaw)`` (meters, radians)."""
    t = np.asarray(transform, dtype=np.float64)
    r, p, yw = matrix_to_rpy(t[:3, :3])
    return (float(t[0, 3]), float(t[1, 3]), float(t[2, 3]), r, p, yw)


def _rot_err_vec(r_cur: np.ndarray, r_des: np.ndarray) -> np.ndarray:
    """3D axis-angle rotation error vector in world frame mapping ``r_cur -> r_des``."""
    r_rel = r_des @ r_cur.T
    cos_theta = max(-1.0, min(1.0, 0.5 * (float(np.trace(r_rel)) - 1.0)))
    theta = math.acos(cos_theta)
    if theta < 1e-9:
        return np.zeros(3, dtype=np.float64)
    skew = np.array([r_rel[2, 1] - r_rel[1, 2], r_rel[0, 2] - r_rel[2, 0], r_rel[1, 0] - r_rel[0, 1]], dtype=np.float64)
    sin_theta = math.sin(theta)
    if abs(sin_theta) < 1e-7:
        return 0.5 * skew
    return (theta / (2.0 * sin_theta)) * skew


def _precompute_origin_matrices() -> tuple[np.ndarray, ...]:
    mats = []
    for xyz, rpy in _PIPER_URDF_ORIGINS:
        m = np.eye(4, dtype=np.float64)
        m[:3, :3] = rpy_to_matrix(*rpy)
        m[:3, 3] = xyz
        mats.append(m)
    return tuple(mats)


_ORIGIN_MATS: tuple[np.ndarray, ...] = _precompute_origin_matrices()


@dataclass(frozen=True)
class KinematicChainResult:
    """All link and TCP transforms in ``world`` frame for one 6-DoF Piper configuration."""

    T_world_base: np.ndarray
    T_world_links: tuple[np.ndarray, ...]  # length 6: link1 .. link6
    T_world_tcp: np.ndarray

    @property
    def flange_pose6(self) -> tuple[float, float, float, float, float, float]:
        return matrix_to_pose6(self.T_world_links[5])

    @property
    def tcp_pose6(self) -> tuple[float, float, float, float, float, float]:
        return matrix_to_pose6(self.T_world_tcp)


@dataclass(frozen=True)
class IKSolution:
    """Result of constrained 6-DoF Piper inverse kinematics."""

    success: bool
    joints_rad: tuple[float, float, float, float, float, float]
    position_error_m: float
    orientation_error_rad: float
    reason: str | None = None


class PiperKinematics:
    """Analytical URDF forward kinematics & box-constrained damped-least-squares IK for one Piper arm."""

    def __init__(
        self,
        *,
        T_world_from_base: Sequence[Sequence[float]] | np.ndarray | None = None,
        tcp_offset_z_m: float = DEFAULT_TCP_OFFSET_Z_M,
        joint_limits_rad: Sequence[tuple[float, float]] | None = None,
    ) -> None:
        if T_world_from_base is None:
            self.T_world_base = np.eye(4, dtype=np.float64)
        else:
            self.T_world_base = np.array(T_world_from_base, dtype=np.float64)
            if self.T_world_base.shape != (4, 4):
                raise ValueError("T_world_from_base must be a 4x4 homogeneous matrix")
        self.tcp_offset_z_m = float(tcp_offset_z_m)
        if joint_limits_rad is None:
            self.joint_limits_rad = tuple(
                (math.radians(lo), math.radians(hi)) for lo, hi in DEFAULT_CABLE_JOINT_LIMITS_DEG
            )
        else:
            if len(joint_limits_rad) != 6:
                raise ValueError("Piper requires 6 joint limit pairs")
            self.joint_limits_rad = tuple((float(lo), float(hi)) for lo, hi in joint_limits_rad)

    def forward_chain(self, joints_rad: Sequence[float]) -> KinematicChainResult:
        """Compute ``link1..link6`` and fingertip ``tcp`` 4x4 transforms in ``world`` frame."""
        if len(joints_rad) != 6:
            raise ValueError(f"Expected 6 joint angles in radians, got {len(joints_rad)}")
        cur = self.T_world_base.copy()
        links: list[np.ndarray] = []
        for idx in range(6):
            q = float(joints_rad[idx])
            cq, sq = math.cos(q), math.sin(q)
            rz = np.array(
                [[cq, -sq, 0.0, 0.0], [sq, cq, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
                dtype=np.float64,
            )
            cur = cur @ _ORIGIN_MATS[idx] @ rz
            links.append(cur.copy())
        t_tcp = cur.copy()
        t_tcp[:3, 3] = cur[:3, 3] + cur[:3, 2] * self.tcp_offset_z_m
        return KinematicChainResult(
            T_world_base=self.T_world_base.copy(),
            T_world_links=tuple(links),
            T_world_tcp=t_tcp,
        )

    def fk_pose6(self, joints_rad: Sequence[float], *, use_tcp: bool = True) -> tuple[float, float, float, float, float, float]:
        """Return ``(x, y, z, roll, pitch, yaw)`` in world frame for fingertip TCP (or ``link6`` flange)."""
        chain = self.forward_chain(joints_rad)
        return chain.tcp_pose6 if use_tcp else chain.flange_pose6

    def jacobian_world(self, joints_rad: Sequence[float], *, use_tcp: bool = True) -> tuple[np.ndarray, KinematicChainResult]:
        """Analytical 6x6 geometric Jacobian ``[v; w] = J @ q_dot`` in world frame."""
        chain = self.forward_chain(joints_rad)
        p_end = chain.T_world_tcp[:3, 3] if use_tcp else chain.T_world_links[5][:3, 3]
        jac = np.zeros((6, 6), dtype=np.float64)
        for i in range(6):
            # Each Piper joint i rotates about link_{i+1}'s +Z axis (since Rz(q_i) leaves the Z column unchanged).
            t_link = chain.T_world_links[i]
            z_axis = t_link[:3, 2]
            p_joint = t_link[:3, 3]
            jac[:3, i] = np.cross(z_axis, p_end - p_joint)
            jac[3:, i] = z_axis
        return jac, chain

    def solve_ik(
        self,
        target_pose: Sequence[float] | np.ndarray,
        seed_joints_rad: Sequence[float],
        *,
        use_tcp: bool = True,
        position_tol_m: float = 5e-4,
        orientation_tol_rad: float = 2e-3,
        max_iters: int = 120,
    ) -> IKSolution:
        """Box-projected damped least-squares 6-DoF IK strictly within ``joint_limits_rad``."""
        t_goal = np.asarray(target_pose, dtype=np.float64) if np.asarray(target_pose).shape == (4, 4) else pose6_to_matrix(target_pose)
        p_goal = t_goal[:3, 3]
        r_goal = t_goal[:3, :3]

        lows = np.array([lo for lo, _ in self.joint_limits_rad], dtype=np.float64)
        highs = np.array([hi for _, hi in self.joint_limits_rad], dtype=np.float64)
        q_seed = np.clip(np.asarray(seed_joints_rad, dtype=np.float64), lows, highs)

        seeds = [
            q_seed,
            np.clip(np.array([q_seed[0], max(0.35, q_seed[1]), min(-0.35, q_seed[2]), q_seed[3], 0.0, 0.0]), lows, highs),
            np.clip(np.array([0.0, 0.75, -0.75, 0.55, 0.0, 0.0]), lows, highs),
            np.clip(np.array([0.35, 0.90, -0.90, 0.40, 0.15, 0.0]), lows, highs),
            np.clip(np.array([-0.35, 0.90, -0.90, 0.40, -0.15, 0.0]), lows, highs),
        ]

        best_sol: IKSolution | None = None
        best_cost = float("inf")

        for s_idx, init_q in enumerate(seeds):
            q = init_q.copy()
            damping = 0.035
            for _ in range(max_iters):
                jac, chain = self.jacobian_world(q, use_tcp=use_tcp)
                t_cur = chain.T_world_tcp if use_tcp else chain.T_world_links[5]
                pos_err = p_goal - t_cur[:3, 3]
                rot_err = _rot_err_vec(t_cur[:3, :3], r_goal)
                p_norm = float(np.linalg.norm(pos_err))
                r_norm = float(np.linalg.norm(rot_err))
                if p_norm <= position_tol_m and r_norm <= orientation_tol_rad:
                    break
                err6 = np.concatenate([pos_err, 0.5 * rot_err])
                jjt = jac @ jac.T + (damping * damping) * np.eye(6, dtype=np.float64)
                dq = jac.T @ np.linalg.solve(jjt, err6)
                # Nullspace bias toward seed to keep smooth branch continuity
                null_proj = np.eye(6) - jac.T @ np.linalg.solve(jjt, jac)
                dq = dq + 0.04 * (null_proj @ (q_seed - q))
                max_step = float(np.max(np.abs(dq)))
                if max_step > 0.25:
                    dq *= 0.25 / max_step
                q = np.clip(q + dq, lows, highs)

            chain = self.forward_chain(q)
            t_cur = chain.T_world_tcp if use_tcp else chain.T_world_links[5]
            p_err = float(np.linalg.norm(p_goal - t_cur[:3, 3]))
            r_err = float(np.linalg.norm(_rot_err_vec(t_cur[:3, :3], r_goal)))
            ok = p_err <= position_tol_m and r_err <= orientation_tol_rad
            dist_seed = float(np.linalg.norm(q - q_seed))
            score = (0.0 if ok else 100.0) + p_err * 1000.0 + r_err * 30.0 + dist_seed * 0.2
            if score < best_cost:
                best_cost = score
                best_sol = IKSolution(
                    success=ok,
                    joints_rad=tuple(float(v) for v in q),  # type: ignore[arg-type]
                    position_error_m=p_err,
                    orientation_error_rad=r_err,
                    reason=None if ok else "ik_no_solution",
                )
            if ok and s_idx == 0:
                break

        assert best_sol is not None
        return best_sol

"""Optional GPU-parallel cuRobo 2.0 multi-seed IK and collision-free trajectory planner.

Implements both ``KinematicsModel`` and ``MotionPlanner`` for Plane C
(``RobotEpisodeAdapter``) as well as simulated embodiment adapters. Supports:
1. **Unified multi-tool_frames planning** (one shared cuRobo ``InverseKinematics``
   + ``MotionPlanner`` instance over an entire multi-arm URDF tree with native
   joint solving and inter-arm self-collision checking), and
2. **Independent per-arm planning** (one cuRobo solver pair per arm).

Native ``torch`` and ``curobo`` dependencies are imported lazily only when a
real cuRobo backend is instantiated, so offline CLI validation and non-GPU
robots never require CUDA or cuRobo.
"""

from __future__ import annotations

from collections.abc import Callable, Collection, Mapping, Sequence
from dataclasses import dataclass
import math
from pathlib import Path
import tempfile
import time
from typing import Any, Literal, Protocol
import xml.etree.ElementTree as ET

from pydantic import BaseModel, ConfigDict, Field, model_validator

from evoab.envs.protocol.contracts import FiniteFloat, Pose, PosePathFailure

from .contracts import PlannedPath, PlanningFailure


def capsule_to_spheres(
    start: tuple[float, float, float],
    end: tuple[float, float, float],
    radius: float,
    *,
    max_spacing_ratio: float = 0.65,
) -> list[dict[str, Any]]:
    """Sample overlapping spheres along a capsule axis to match its swept envelope."""
    if radius <= 0:
        raise ValueError("Capsule radius must be positive")
    if max_spacing_ratio <= 0:
        raise ValueError("max_spacing_ratio must be positive")
    length = math.dist(start, end)
    if length <= 1e-6:
        return [{"center": [round(v, 6) for v in start], "radius": round(radius, 6)}]
    max_spacing = radius * max_spacing_ratio
    count = max(2, math.ceil(length / max_spacing) + 1)
    spheres: list[dict[str, Any]] = []
    for index in range(count):
        alpha = index / (count - 1)
        center = [round(a + (b - a) * alpha, 6) for a, b in zip(start, end)]
        spheres.append({"center": center, "radius": round(radius, 6)})
    return spheres


def box_to_spheres(
    center: tuple[float, float, float],
    half_extents: tuple[float, float, float],
    *,
    max_spacing_ratio: float = 0.75,
) -> list[dict[str, Any]]:
    """Fill an axis-aligned link-local box envelope with inscribed overlapping spheres."""
    if any(h <= 0 for h in half_extents):
        raise ValueError("Box half_extents must be positive")
    if max_spacing_ratio <= 0:
        raise ValueError("max_spacing_ratio must be positive")
    cx, cy, cz = center
    hx, hy, hz = half_extents
    radius = min(hx, hy, hz)
    axes: list[list[float]] = []
    for half in (hx, hy, hz):
        span = max(0.0, half - radius)
        if span <= 1e-6:
            axes.append([0.0])
        else:
            step = radius * max_spacing_ratio
            count = max(2, math.ceil(2.0 * span / step) + 1)
            axes.append([-span + 2.0 * span * idx / (count - 1) for idx in range(count)])
    spheres: list[dict[str, Any]] = []
    for dx in axes[0]:
        for dy in axes[1]:
            for dz in axes[2]:
                spheres.append({
                    "center": [round(cx + dx, 6), round(cy + dy, 6), round(cz + dz, 6)],
                    "radius": round(radius, 6),
                })
    return spheres


def _normalize_quat(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    w, x, y, z = q
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm <= 1e-12:
        raise ValueError("Quaternion must be non-zero")
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    if w < 0.0:
        return (-w, -x, -y, -z)
    return (w, x, y, z)


def _quat_multiply(
    a: tuple[float, float, float, float],
    b: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return _normalize_quat((
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ))


def _quat_rotate(
    q: tuple[float, float, float, float],
    v: tuple[float, float, float],
) -> tuple[float, float, float]:
    w, qx, qy, qz = _normalize_quat(q)
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + w * tx + (qy * tz - qz * ty),
        vy + w * ty + (qz * tx - qx * tz),
        vz + w * tz + (qx * ty - qy * tx),
    )


def pose_compose(first: Pose, second: Pose) -> Pose:
    """Return ``T_first * T_second`` for rigid-body SE(3) transforms."""
    q1 = _normalize_quat(tuple(float(v) for v in first.quaternion))
    q2 = _normalize_quat(tuple(float(v) for v in second.quaternion))
    p1 = tuple(float(v) for v in first.position)
    p2 = tuple(float(v) for v in second.position)
    rotated = _quat_rotate(q1, p2)
    return Pose(
        position=(p1[0] + rotated[0], p1[1] + rotated[1], p1[2] + rotated[2]),
        quaternion=_quat_multiply(q1, q2),
    )


def pose_inverse(transform: Pose) -> Pose:
    """Return ``(T_transform)^{-1}`` for a rigid-body SE(3) transform."""
    w, x, y, z = _normalize_quat(tuple(float(v) for v in transform.quaternion))
    q_inv = (w, -x, -y, -z)
    px, py, pz = (float(v) for v in transform.position)
    rx, ry, rz = _quat_rotate(q_inv, (-px, -py, -pz))
    return Pose(position=(rx, ry, rz), quaternion=q_inv)


def _validate_joint_limits_map(
    joint_limits: Mapping[str, tuple[float, float]] | None,
) -> None:
    if not joint_limits:
        return
    for name, (lower, upper) in joint_limits.items():
        if not name:
            raise ValueError("Joint name in joint_limits must be non-empty")
        if float(lower) >= float(upper):
            raise ValueError(f"Invalid joint_limits for {name!r}: lower ({lower}) must be < upper ({upper})")


def _validate_extra_spheres_map(
    extra_spheres: Mapping[str, Sequence[Mapping[str, Any]]] | None,
) -> None:
    if not extra_spheres:
        return
    for link, spheres in extra_spheres.items():
        if not link:
            raise ValueError("Link name in extra_spheres must be non-empty")
        for item in spheres:
            center = item.get("center")
            radius = item.get("radius")
            if not isinstance(center, (list, tuple)) or len(center) != 3:
                raise ValueError(f"extra_spheres[{link!r}] entries require a 3-element 'center'")
            if not isinstance(radius, (int, float)) or not math.isfinite(float(radius)) or float(radius) <= 0.0:
                raise ValueError(f"extra_spheres[{link!r}] entries require a positive finite 'radius'")


class CuboidObstacle(BaseModel):
    """Static axis-aligned or oriented cuboid obstacle in a reference frame."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    name: str = Field(min_length=1)
    dims: tuple[FiniteFloat, FiniteFloat, FiniteFloat]
    pose: tuple[
        FiniteFloat,
        FiniteFloat,
        FiniteFloat,
        FiniteFloat,
        FiniteFloat,
        FiniteFloat,
        FiniteFloat,
    ] = (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)

    @model_validator(mode="after")
    def _validate(self):
        if any(d <= 0 for d in self.dims):
            raise ValueError("Cuboid dimensions must be positive")
        quat_norm = math.sqrt(sum(v * v for v in self.pose[3:]))
        if quat_norm <= 1e-6:
            raise ValueError("Cuboid pose quaternion must be non-zero")
        return self

    def in_base_frame(self, world_from_base: Pose) -> CuboidObstacle:
        """Express a world-frame cuboid in ``base`` coordinates via ``T_base_from_world``."""
        obs_world = Pose(position=self.pose[:3], quaternion=self.pose[3:])
        obs_base = pose_compose(pose_inverse(world_from_base), obs_world)
        return self.model_copy(update={"pose": (*obs_base.position, *obs_base.quaternion)})


class CuRoboArmConfig(BaseModel):
    """Per-arm cuRobo configuration (standalone per-arm YAML or one tool_frame in a unified multi-arm model)."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    robot_config_path: Path | None = None
    urdf_path: Path | None = None
    base_link: str | None = None
    ee_link: str | None = None
    joint_names: list[str] | None = None
    lock_joints: dict[str, FiniteFloat] | None = None
    joint_limits: dict[str, tuple[FiniteFloat, FiniteFloat]] | None = None
    extra_spheres: dict[str, list[dict[str, Any]]] | None = None
    tool_pose_offset: Pose | None = None

    @model_validator(mode="after")
    def _validate_arm(self):
        if self.joint_names is not None:
            if not self.joint_names or len(set(self.joint_names)) != len(self.joint_names):
                raise ValueError("joint_names must be non-empty and contain distinct joint names")
        _validate_joint_limits_map(self.joint_limits)
        _validate_extra_spheres_map(self.extra_spheres)
        return self

    def resolve_paths(self, base_dir: Path) -> CuRoboArmConfig:
        updates: dict[str, Any] = {}
        if self.robot_config_path is not None:
            robot_cfg = self.robot_config_path.expanduser()
            if not robot_cfg.is_absolute():
                robot_cfg = (base_dir / robot_cfg).resolve()
            updates["robot_config_path"] = robot_cfg
        if self.urdf_path is not None:
            urdf = self.urdf_path.expanduser()
            if not urdf.is_absolute():
                urdf = (base_dir / urdf).resolve()
            updates["urdf_path"] = urdf
        return self.model_copy(update=updates)


class CuRoboConfig(BaseModel):
    """Configuration for the optional Plane C cuRobo 2.0 IK + MotionPlanner plugin.

    Supports two topologies:
    - **Unified multi-tool_frames mode**: set top-level ``robot_config_path`` (and
      optional ``urdf_path`` / ``base_link``); each arm in ``arms`` declares its
      ``ee_link`` and ``joint_names`` slice within the shared URDF tree. One cuRobo
      solver pair plans all ``tool_frames`` jointly with native inter-arm collision.
    - **Independent per-arm mode**: omit top-level ``robot_config_path`` and supply
      ``arms.<side>.robot_config_path`` for each arm.
    """

    model_config = ConfigDict(extra="forbid", frozen=True)

    robot_config_path: Path | None = None
    urdf_path: Path | None = None
    base_link: str | None = None
    lock_joints: dict[str, FiniteFloat] | None = None
    joint_limits: dict[str, tuple[FiniteFloat, FiniteFloat]] | None = None
    extra_spheres: dict[str, list[dict[str, Any]]] | None = None
    arms: dict[str, CuRoboArmConfig] = Field(min_length=1)
    device: str = Field(default="cuda:0", min_length=1)
    dtype: Literal["float32", "float16"] = "float32"
    num_ik_seeds: int = Field(default=32, ge=1, le=256)
    num_trajopt_seeds: int = Field(default=12, ge=1, le=64)
    num_graph_seeds: int = Field(default=12, ge=1, le=64)
    interpolation_dt: FiniteFloat = Field(default=0.04, gt=0.001, le=0.5)
    position_threshold_m: FiniteFloat = Field(default=0.005, gt=0.0001, le=0.1)
    rotation_threshold_rad: FiniteFloat = Field(default=0.05, gt=0.001, le=0.5)
    self_collision_check: bool = True
    use_cuda_graph: bool = True
    warmup: bool = True
    max_plan_attempts: int = Field(default=2, ge=1, le=10)
    max_world_cuboids: int = Field(default=16, ge=1, le=256)
    table_height_z: FiniteFloat | None = None
    table_extent_xy_m: tuple[FiniteFloat, FiniteFloat] = (2.5, 2.5)
    table_thickness_m: FiniteFloat = Field(default=0.05, gt=0.001, le=1.0)
    cuboids: list[CuboidObstacle] = Field(default_factory=list)
    world_config_path: Path | None = None

    @property
    def is_unified(self) -> bool:
        """Return True when all configured arms share one multi-tool_frames cuRobo model."""
        return self.robot_config_path is not None

    @model_validator(mode="after")
    def _validate(self):
        if any(extent <= 0 for extent in self.table_extent_xy_m):
            raise ValueError("table_extent_xy_m must contain positive extents")
        _validate_joint_limits_map(self.joint_limits)
        _validate_extra_spheres_map(self.extra_spheres)
        if self.robot_config_path is not None:
            for side, arm in self.arms.items():
                if arm.robot_config_path is not None or arm.urdf_path is not None or arm.base_link is not None:
                    raise ValueError(
                        f"Unified multi-arm CuRoboConfig sets robot_config_path at the top level; "
                        f"omit robot_config_path/urdf_path/base_link on arm {side!r}"
                    )
            if len(self.arms) > 1:
                ee_links: list[str] = []
                seen_joints: set[str] = set()
                for side, arm in self.arms.items():
                    if not arm.ee_link:
                        raise ValueError(f"Unified multi-arm CuRoboConfig requires ee_link on arm {side!r}")
                    if not arm.joint_names:
                        raise ValueError(f"Unified multi-arm CuRoboConfig requires joint_names on arm {side!r}")
                    ee_links.append(arm.ee_link)
                    overlap = seen_joints.intersection(arm.joint_names)
                    if overlap:
                        raise ValueError(f"Arm joint_names must be disjoint across arms; duplicate {sorted(overlap)}")
                    seen_joints.update(arm.joint_names)
                if len(set(ee_links)) != len(ee_links):
                    raise ValueError(f"Unified multi-arm CuRoboConfig requires distinct ee_link per arm, got {ee_links}")
        else:
            if self.urdf_path is not None or self.base_link is not None:
                raise ValueError("Top-level urdf_path/base_link require top-level robot_config_path (unified mode)")
            for side, arm in self.arms.items():
                if arm.robot_config_path is None:
                    raise ValueError(f"Arm {side!r} requires robot_config_path when top-level robot_config_path is unset")
        return self

    def resolve_paths(self, base_dir: Path) -> CuRoboConfig:
        resolved_arms = {side: arm.resolve_paths(base_dir) for side, arm in self.arms.items()}
        updates: dict[str, Any] = {"arms": resolved_arms}
        for attr in ("robot_config_path", "urdf_path", "world_config_path"):
            raw = getattr(self, attr)
            if raw is not None:
                expanded = raw.expanduser()
                updates[attr] = expanded if expanded.is_absolute() else (base_dir / expanded).resolve()
        return self.model_copy(update=updates)

    def build_world_dict(self) -> dict[str, Any]:
        """Build a cuRobo-compatible static obstacle dictionary (table + cuboids)."""
        cuboids: dict[str, dict[str, Any]] = {}
        if self.table_height_z is not None:
            half_t = self.table_thickness_m / 2.0
            cuboids["evoab_table"] = {
                "dims": [float(self.table_extent_xy_m[0]), float(self.table_extent_xy_m[1]), float(self.table_thickness_m)],
                "pose": [0.0, 0.0, float(self.table_height_z - half_t), 1.0, 0.0, 0.0, 0.0],
            }
        for item in self.cuboids:
            cuboids[item.name] = {
                "dims": [float(v) for v in item.dims],
                "pose": [float(v) for v in item.pose],
            }
        return {"cuboid": cuboids} if cuboids else {}


@dataclass(frozen=True)
class ArmIKResult:
    """Result of one single-arm multi-seed IK query."""

    success: bool
    joints: list[float] | None = None
    reason: str | None = None
    position_error_m: float | None = None
    rotation_error_rad: float | None = None


@dataclass(frozen=True)
class ArmPlanResult:
    """Result of one single-arm collision-free trajectory planning query."""

    success: bool
    trajectory: list[list[float]] = ()
    dt_s: float | None = None
    reason: str | None = None
    message: str | None = None
    planning_time_s: float | None = None


@dataclass(frozen=True)
class MultiArmIKResult:
    """Result of one unified multi-arm multi-seed IK query."""

    success: bool
    joints: dict[str, list[float]] | None = None
    reason: str | None = None
    arm: str | None = None
    position_error_m: float | None = None
    rotation_error_rad: float | None = None


@dataclass(frozen=True)
class MultiArmPlanResult:
    """Result of one unified multi-arm collision-free trajectory planning query."""

    success: bool
    trajectory: list[dict[str, list[float]]] = ()
    dt_s: float | None = None
    reason: str | None = None
    arm: str | None = None
    message: str | None = None
    planning_time_s: float | None = None


class ArmPlannerBackend(Protocol):
    """Per-arm backend interface separating cuRobo native calls from Plane C orchestration."""

    def fk(self, joints: list[float]) -> Pose: ...
    def solve_ik(self, seed_joints: list[float], target: Pose) -> ArmIKResult: ...
    def plan_single(self, start_joints: list[float], target: Pose) -> ArmPlanResult: ...
    def close(self) -> None: ...


class UnifiedPlannerBackend(Protocol):
    """Unified multi-tool_frames backend solving all configured arms jointly in one URDF tree."""

    def fk(self, joints: Mapping[str, Sequence[float]]) -> dict[str, Pose]: ...
    def solve_ik(
        self,
        seed_joints: Mapping[str, Sequence[float]],
        targets: Mapping[str, Pose],
        *,
        held_sides: Collection[str] = (),
    ) -> MultiArmIKResult: ...
    def plan_multi(
        self,
        start_joints: Mapping[str, Sequence[float]],
        targets: Mapping[str, Pose],
        *,
        held_sides: Collection[str] = (),
    ) -> MultiArmPlanResult: ...
    def close(self) -> None: ...


def _map_curobo_failure(status: str) -> str:
    upper = status.upper()
    if "SELF_COLLISION" in upper:
        return "self_collision"
    if "WORLD_COLLISION" in upper or "COLLISION" in upper:
        return "obstacle_collision"
    if "IK" in upper or "LIMIT" in upper:
        return "ik_no_solution"
    return "planning_failed"


def _diagnose_curobo_ik_failure(
    ik_solver: Any,
    goal: Any,
    current_state: Any,
    *,
    pos_tol: float,
    rot_tol: float,
    self_collision_check: bool = True,
) -> str:
    """Distinguish self_collision, obstacle_collision, and ik_no_solution on failed cuRobo 2.0 IK queries.

    In cuRobo 2.0, L-BFGS collision repulsion pushes colliding seeds away from the goal
    before termination. Solving once with optimizer collision costs temporarily disabled
    and evaluating the kinematic solutions through ``ik_solver.metrics_rollout`` proves
    whether the pose is kinematically reachable and which constraint rejected it.
    """
    try:
        metrics_rollout = getattr(ik_solver, "metrics_rollout", None)
        get_rollouts = getattr(ik_solver, "get_all_rollout_instances", None)
        if metrics_rollout is None or not callable(get_rollouts):
            return "ik_no_solution"
        toggle_names = (*(("self_collision",) if self_collision_check else ()), "scene_collision")
        toggled: list[tuple[Any, str]] = []
        for rollout in get_rollouts():
            if rollout is metrics_rollout:
                continue
            comp_names = set(rollout.get_cost_component_names())
            for cname in toggle_names:
                if cname in comp_names:
                    toggled.append((rollout, cname))
        try:
            for rollout, cname in toggled:
                rollout.disable_cost_component(cname)
            unconstrained = ik_solver.solve_pose(goal, current_state=current_state)
        finally:
            for rollout, cname in toggled:
                rollout.enable_cost_component(cname)

        dof = len(ik_solver.joint_names)
        seeds = unconstrained.optimized_seeds.reshape(-1, 1, dof)
        metrics = metrics_rollout.compute_metrics_from_action(seeds)
        conv_map = {
            str(n): v.reshape(seeds.shape[0], -1).max(dim=1).values
            for n, v in zip(metrics.convergence.names, metrics.convergence.values)
        }
        p_err = conv_map.get("tool_pose_position_tolerance")
        r_err = conv_map.get("tool_pose_orientation_tolerance")
        if p_err is None or r_err is None:
            return "ik_no_solution"
        hit = (p_err <= pos_tol) & (r_err <= rot_tol)
        if not bool(hit.any().item()):
            return "ik_no_solution"
        constraints = metrics.costs_and_constraints.constraints
        c_map = {
            str(n): v.reshape(seeds.shape[0], -1).max(dim=1).values
            for n, v in zip(constraints.names, constraints.values)
        }
        if self_collision_check and "self_collision" in c_map and float(c_map["self_collision"][hit].min().item()) > 0.0:
            return "self_collision"
        if "scene_collision" in c_map and float(c_map["scene_collision"][hit].min().item()) > 0.0:
            return "obstacle_collision"
    except Exception:  # noqa: BLE001 - diagnostic refinement must never mask original IK failure
        pass
    return "ik_no_solution"


def _read_urdf_joint_bounds(urdf_path: Path) -> dict[str, tuple[float, float]]:
    """Read active joint [lower, upper] bounds from a URDF file when available."""
    if not urdf_path.is_file():
        return {}
    root = ET.parse(urdf_path).getroot()
    bounds: dict[str, tuple[float, float]] = {}
    for joint in root.findall("joint"):
        if joint.attrib.get("type") == "fixed":
            continue
        limit = joint.find("limit")
        if limit is None or "lower" not in limit.attrib or "upper" not in limit.attrib:
            continue
        name = joint.attrib.get("name", "")
        if name:
            bounds[name] = (float(limit.attrib["lower"]), float(limit.attrib["upper"]))
    return bounds


def _sanitize_urdf_for_curobo(
    urdf_path: Path,
    default_velocity: float = 3.14,
    *,
    joint_limits: Mapping[str, tuple[float, float]] | None = None,
) -> tuple[Path, Path | None]:
    """Return a cuRobo-compatible URDF path, applying optional joint_limits intersections and fixing velocity='0'."""
    if not urdf_path.is_file():
        if joint_limits:
            raise FileNotFoundError(f"Cannot apply joint_limits: URDF file not found at {urdf_path}")
        return urdf_path, None
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    positive_vel: dict[str, str] = {}
    positive_eff: dict[str, str] = {}
    active_joints: dict[str, ET.Element] = {}
    needs_patch = bool(joint_limits)

    for joint in root.findall("joint"):
        jtype = joint.attrib.get("type", "")
        if jtype == "fixed":
            continue
        name = joint.attrib.get("name", "")
        active_joints[name] = joint
        limit = joint.find("limit")
        if limit is None:
            continue
        vel = float(limit.attrib.get("velocity", "0") or 0.0)
        eff = float(limit.attrib.get("effort", "0") or 0.0)
        if vel > 0.0:
            positive_vel[name] = limit.attrib["velocity"]
        else:
            needs_patch = True
        if eff > 0.0:
            positive_eff[name] = limit.attrib["effort"]

    if joint_limits:
        for name, (override_lo, override_hi) in joint_limits.items():
            if name not in active_joints:
                raise ValueError(f"Unknown or fixed URDF joint in joint_limits: {name!r}")
            joint = active_joints[name]
            limit = joint.find("limit")
            if limit is None:
                limit = ET.SubElement(joint, "limit")
                limit.set("effort", "100")
                limit.set("velocity", f"{default_velocity:g}")
            lo_f, hi_f = float(override_lo), float(override_hi)
            if joint.attrib.get("type") == "continuous":
                joint.set("type", "revolute")
                eff_lo, eff_hi = lo_f, hi_f
            else:
                urdf_lo = float(limit.attrib["lower"]) if "lower" in limit.attrib else lo_f
                urdf_hi = float(limit.attrib["upper"]) if "upper" in limit.attrib else hi_f
                eff_lo = max(urdf_lo, lo_f)
                eff_hi = min(urdf_hi, hi_f)
                if eff_lo >= eff_hi:
                    raise ValueError(
                        f"joint_limits override [{lo_f}, {hi_f}] for {name!r} has empty intersection "
                        f"with URDF limits [{urdf_lo}, {urdf_hi}]"
                    )
            limit.set("lower", f"{eff_lo:.8g}")
            limit.set("upper", f"{eff_hi:.8g}")

    if not needs_patch:
        return urdf_path, None

    urdf_dir = urdf_path.resolve().parent
    for joint in root.findall("joint"):
        if joint.attrib.get("type") == "fixed":
            continue
        limit = joint.find("limit")
        if limit is None:
            continue
        name = joint.attrib.get("name", "")
        mirror = (
            "right_" + name.removeprefix("left_")
            if name.startswith("left_")
            else ("left_" + name.removeprefix("right_") if name.startswith("right_") else "")
        )
        if float(limit.attrib.get("velocity", "0") or 0.0) <= 0.0:
            limit.set("velocity", positive_vel.get(mirror, f"{default_velocity:g}"))
        if float(limit.attrib.get("effort", "0") or 0.0) <= 0.0 and mirror in positive_eff:
            limit.set("effort", positive_eff[mirror])

    for mesh in root.findall(".//mesh"):
        filename = mesh.attrib.get("filename", "")
        if filename and "://" not in filename and not Path(filename).is_absolute():
            mesh.set("filename", str((urdf_dir / filename).resolve()))

    fd, tmp_name = tempfile.mkstemp(prefix="evoab_curobo_", suffix=".urdf")
    tmp_path = Path(tmp_name)
    try:
        with open(fd, "wb") as handle:
            tree.write(handle, encoding="utf-8", xml_declaration=True)
    except BaseException:
        tmp_path.unlink(missing_ok=True)
        raise
    return tmp_path, tmp_path


def _filter_urdf_lock_joints(
    urdf_path: Path,
    base_link: str,
    target_links: Sequence[str],
    lock_joints: Mapping[str, float],
    *,
    active_joints: Collection[str] = (),
) -> dict[str, float]:
    """Keep only non-fixed, non-active lock_joints in the URDF kinematic subtree from base_link."""
    active_set = set(active_joints)
    filtered_input = {k: float(v) for k, v in lock_joints.items() if k not in active_set}
    if not filtered_input or not urdf_path.is_file():
        return filtered_input
    root = ET.parse(urdf_path).getroot()
    by_child: dict[str, ET.Element] = {}
    for joint in root.findall("joint"):
        child_el = joint.find("child")
        if child_el is not None and "link" in child_el.attrib:
            by_child[child_el.attrib["link"]] = joint

    subtree_active_joints: set[str] = set()
    for link in target_links:
        cursor = link
        visited: set[str] = set()
        while cursor != base_link and cursor in by_child and cursor not in visited:
            visited.add(cursor)
            joint = by_child[cursor]
            if joint.attrib.get("type") != "fixed":
                subtree_active_joints.add(joint.attrib["name"])
            parent_el = joint.find("parent")
            if parent_el is None or "link" not in parent_el.attrib:
                break
            cursor = parent_el.attrib["link"]
    return {name: val for name, val in filtered_input.items() if name in subtree_active_joints}


def _urdf_subtree_links_for_joints(
    urdf_path: Path,
    joint_names: Collection[str],
) -> set[str]:
    """Return all descendant links driven by ``joint_names`` (including fixed children such as grippers)."""
    if not urdf_path.is_file():
        return set()
    root = ET.parse(urdf_path).getroot()
    children_by_parent: dict[str, list[str]] = {}
    seeds: set[str] = set()
    target_set = set(joint_names)
    for joint in root.findall("joint"):
        parent_el = joint.find("parent")
        child_el = joint.find("child")
        if parent_el is None or child_el is None:
            continue
        p_link = parent_el.attrib.get("link", "")
        c_link = child_el.attrib.get("link", "")
        if p_link and c_link:
            children_by_parent.setdefault(p_link, []).append(c_link)
            if joint.attrib.get("name", "") in target_set:
                seeds.add(c_link)
    owned = set(seeds)
    queue = list(seeds)
    while queue:
        current = queue.pop()
        for child in children_by_parent.get(current, ()):
            if child not in owned:
                owned.add(child)
                queue.append(child)
    return owned


def _merge_extra_spheres(
    kinematics_cfg: dict[str, Any],
    *extra_maps: Mapping[str, Sequence[Mapping[str, Any]]] | None,
) -> None:
    merged_extra: dict[str, list[dict[str, Any]]] = {}
    for extra in extra_maps:
        if not extra:
            continue
        for link, spheres in extra.items():
            for item in spheres:
                merged_extra.setdefault(link, []).append({
                    "center": [float(c) for c in item["center"]],
                    "radius": float(item["radius"]),
                })
    if not merged_extra:
        return
    spheres_cfg = {
        link: [dict(item) for item in items]
        for link, items in (kinematics_cfg.get("collision_spheres") or {}).items()
    }
    link_names = list(kinematics_cfg.get("collision_link_names") or list(spheres_cfg.keys()))
    sc_buffer = dict(kinematics_cfg.get("self_collision_buffer") or {})
    for link, items in merged_extra.items():
        spheres_cfg.setdefault(link, []).extend(items)
        if link not in link_names:
            link_names.append(link)
        sc_buffer.setdefault(link, 0.0)
    kinematics_cfg["collision_spheres"] = spheres_cfg
    kinematics_cfg["collision_link_names"] = link_names
    kinematics_cfg["self_collision_buffer"] = sc_buffer


def _remap_cspace_for_joints(
    cspace_raw: Mapping[str, Any] | None,
    target_joints: Sequence[str],
    joint_bounds: Mapping[str, tuple[float, float]] | None = None,
) -> dict[str, Any]:
    """Align per-joint CSpaceConfig lists with ``target_joints`` and clamp defaults into URDF limits."""
    cspace = dict(cspace_raw or {})
    joints = list(target_joints)
    old_names = list(cspace.get("joint_names") or ())
    old_idx = {name: idx for idx, name in enumerate(old_names)}
    per_joint_keys = (
        "default_joint_position",
        "cspace_distance_weight",
        "null_space_weight",
        "null_space_maximum_distance",
        "max_acceleration",
        "max_jerk",
        "velocity_scale",
        "acceleration_scale",
        "jerk_scale",
    )
    for key in per_joint_keys:
        if key not in cspace or not isinstance(cspace[key], list):
            continue
        vals = cspace[key]
        fallback = 0.0 if key == "default_joint_position" else (float(vals[0]) if vals else 1.0)
        if old_names and len(vals) == len(old_names):
            cspace[key] = [float(vals[old_idx[j]]) if j in old_idx else fallback for j in joints]
        elif len(vals) != len(joints):
            cspace[key] = [fallback] * len(joints)
        else:
            cspace[key] = [float(v) for v in vals]

    defaults = list(cspace.get("default_joint_position") or [0.0] * len(joints))
    if joint_bounds:
        clamped: list[float] = []
        for jname, val in zip(joints, defaults):
            if jname in joint_bounds:
                lo, hi = joint_bounds[jname]
                margin = min(1e-4, 0.25 * (hi - lo))
                clamped.append(min(max(float(val), lo + margin), hi - margin))
            else:
                clamped.append(float(val))
        defaults = clamped
    cspace["joint_names"] = joints
    cspace["default_joint_position"] = defaults
    cspace.setdefault("cspace_distance_weight", [1.0] * len(joints))
    cspace.setdefault("null_space_weight", [1.0] * len(joints))
    cspace.setdefault("max_acceleration", 4.0)
    cspace.setdefault("max_jerk", 40.0)
    return cspace


def _fold_nearest_equivalent(
    joints: Sequence[float],
    reference: Sequence[float],
    lowers: Sequence[float] | None,
    uppers: Sequence[float] | None,
) -> list[float]:
    """Fold 2*pi-periodic revolute solutions to the turn closest to ``reference`` within limits."""
    if lowers is None or uppers is None:
        return [float(v) for v in joints]
    two_pi = 2.0 * math.pi
    folded: list[float] = []
    for q, ref, lo, hi in zip(joints, reference, lowers, uppers):
        q_f, ref_f, lo_f, hi_f = float(q), float(ref), float(lo), float(hi)
        if hi_f - lo_f < two_pi:
            folded.append(q_f)
            continue
        best = q_f
        best_dist = abs(q_f - ref_f)
        k_center = round((ref_f - q_f) / two_pi)
        for k in (k_center - 1, k_center, k_center + 1):
            cand = q_f + k * two_pi
            if lo_f + 1e-4 <= cand <= hi_f - 1e-4 and abs(cand - ref_f) < best_dist - 1e-6:
                best = cand
                best_dist = abs(cand - ref_f)
        folded.append(best)
    return folded


def _build_initial_curobo_scene(config: CuRoboConfig, load_yaml: Callable[[str], Any], Cuboid: Any, Scene: Any):
    cuboids: list[Any] = []
    if config.world_config_path is not None:
        world_yaml = dict(load_yaml(str(config.world_config_path)))
        for name, item in (world_yaml.get("cuboid") or {}).items():
            cuboids.append(Cuboid(name=str(name), dims=list(item["dims"]), pose=list(item["pose"])))
    extra_world = config.build_world_dict()
    for name, item in (extra_world.get("cuboid") or {}).items():
        cuboids.append(Cuboid(name=str(name), dims=list(item["dims"]), pose=list(item["pose"])))
    if not cuboids:
        # Allocate a far-away sentinel OBB so collision_cache supports live update_world() calls.
        cuboids.append(Cuboid(name="_evoab_sentinel", dims=[0.01, 0.01, 0.01], pose=[0.0, 0.0, -100.0, 1.0, 0.0, 0.0, 0.0]))
    scene_model = Scene(cuboid=cuboids)
    obb_cache = {"obb": max(int(config.max_world_cuboids), len(cuboids) + 4)}
    return scene_model, obb_cache


def _build_curobo_arm_backend(side: str, arm_cfg: CuRoboArmConfig, config: CuRoboConfig) -> ArmPlannerBackend:
    """Lazily import torch and cuRobo 2.0 and construct a GPU-backed single-arm backend."""
    assert arm_cfg.robot_config_path is not None
    try:
        import torch
        from curobo.config_io import load_yaml
        from curobo.inverse_kinematics import InverseKinematics, InverseKinematicsCfg
        from curobo.motion_planner import MotionPlanner as CuRoboNativeMotionPlanner
        from curobo.motion_planner import MotionPlannerCfg
        from curobo.scene import Cuboid, Scene
        from curobo.types import DeviceCfg, GoalToolPose, JointState, Pose as CuRoboPose
    except ImportError as error:
        raise RuntimeError(
            "cuRobo motion planner requires NVIDIA CUDA, PyTorch, and cuRobo 2.0 installed on the robot host"
        ) from error

    torch_dtype = torch.float32 if config.dtype == "float32" else torch.float16
    device_cfg = DeviceCfg(device=torch.device(config.device), dtype=torch_dtype)

    robot_yaml = load_yaml(str(arm_cfg.robot_config_path))
    robot_dict = dict(robot_yaml.get("robot_cfg", robot_yaml))
    kinematics_cfg = dict(robot_dict.get("kinematics", {}))
    if arm_cfg.urdf_path is not None:
        kinematics_cfg["urdf_path"] = str(arm_cfg.urdf_path)
    elif "urdf_path" in kinematics_cfg:
        raw_urdf = Path(str(kinematics_cfg["urdf_path"])).expanduser()
        if not raw_urdf.is_absolute():
            candidate = (arm_cfg.robot_config_path.parent / raw_urdf).resolve()
            if candidate.is_file():
                kinematics_cfg["urdf_path"] = str(candidate)
    if arm_cfg.base_link is not None:
        kinematics_cfg["base_link"] = arm_cfg.base_link
    if arm_cfg.ee_link is not None:
        kinematics_cfg["tool_frames"] = [arm_cfg.ee_link]

    merged_limits: dict[str, tuple[float, float]] = {}
    for lim_map in (config.joint_limits, arm_cfg.joint_limits):
        if lim_map:
            merged_limits.update({k: (float(v[0]), float(v[1])) for k, v in lim_map.items()})

    temp_urdf: Path | None = None
    if kinematics_cfg.get("urdf_path"):
        patched_urdf, temp_urdf = _sanitize_urdf_for_curobo(
            Path(str(kinematics_cfg["urdf_path"])),
            joint_limits=merged_limits or None,
        )
        kinematics_cfg["urdf_path"] = str(patched_urdf)

    urdf_bounds = (
        _read_urdf_joint_bounds(Path(str(kinematics_cfg["urdf_path"])))
        if kinematics_cfg.get("urdf_path")
        else {}
    )
    target_joints = list(arm_cfg.joint_names or (kinematics_cfg.get("cspace") or {}).get("joint_names") or ())
    if target_joints:
        kinematics_cfg["cspace"] = _remap_cspace_for_joints(
            kinematics_cfg.get("cspace"),
            target_joints,
            urdf_bounds,
        )

    _merge_extra_spheres(kinematics_cfg, config.extra_spheres, arm_cfg.extra_spheres)

    merged_locks: dict[str, float] = {}
    for lock_map in (kinematics_cfg.get("lock_joints"), config.lock_joints, arm_cfg.lock_joints):
        if lock_map:
            merged_locks.update({k: float(v) for k, v in lock_map.items()})
    if merged_locks:
        if kinematics_cfg.get("urdf_path"):
            target_links = [
                *(kinematics_cfg.get("tool_frames") or ()),
                *(kinematics_cfg.get("collision_link_names") or ()),
            ]
            filtered_locks = _filter_urdf_lock_joints(
                Path(str(kinematics_cfg["urdf_path"])),
                str(kinematics_cfg["base_link"]),
                target_links,
                merged_locks,
                active_joints=target_joints,
            )
        else:
            filtered_locks = {k: v for k, v in merged_locks.items() if k not in set(target_joints)}
        if filtered_locks:
            kinematics_cfg["lock_joints"] = filtered_locks
        else:
            kinematics_cfg.pop("lock_joints", None)

    robot_dict = {"robot_cfg": {**robot_dict, "kinematics": kinematics_cfg}}
    scene_model, obb_cache = _build_initial_curobo_scene(config, load_yaml, Cuboid, Scene)

    try:
        ik_cfg = InverseKinematicsCfg.create(
            robot=robot_dict,
            scene_model=scene_model,
            collision_cache=obb_cache,
            self_collision_check=config.self_collision_check,
            device_cfg=device_cfg,
            num_seeds=config.num_ik_seeds,
            position_tolerance=config.position_threshold_m,
            orientation_tolerance=config.rotation_threshold_rad,
            use_cuda_graph=config.use_cuda_graph,
        )
        ik_solver = InverseKinematics(ik_cfg)

        mp_cfg = MotionPlannerCfg.create(
            robot=robot_dict,
            scene_model=scene_model,
            collision_cache=obb_cache,
            self_collision_check=config.self_collision_check,
            device_cfg=device_cfg,
            num_ik_seeds=config.num_ik_seeds,
            num_trajopt_seeds=config.num_trajopt_seeds,
            position_tolerance=config.position_threshold_m,
            orientation_tolerance=config.rotation_threshold_rad,
            use_cuda_graph=config.use_cuda_graph,
        )
        if getattr(mp_cfg, "trajopt_solver_cfg", None) is not None and hasattr(mp_cfg.trajopt_solver_cfg, "interpolation_dt"):
            mp_cfg.trajopt_solver_cfg.interpolation_dt = float(config.interpolation_dt)
        motion_planner = CuRoboNativeMotionPlanner(mp_cfg)
        if config.warmup:
            motion_planner.warmup(enable_graph=True, num_warmup_iterations=2)
    except BaseException:
        if temp_urdf is not None:
            temp_urdf.unlink(missing_ok=True)
        raise

    tool_frame = ik_solver.tool_frames[0]
    joint_names = list(ik_solver.joint_names)
    lowers: list[float] | None = None
    uppers: list[float] | None = None
    kin_limits = getattr(getattr(ik_solver, "kinematics", None), "get_joint_limits", None)
    if callable(kin_limits):
        try:
            jl = kin_limits()
            lowers = jl.position[0].reshape(-1).detach().cpu().tolist()
            uppers = jl.position[1].reshape(-1).detach().cpu().tolist()
        except Exception:  # noqa: BLE001 - optional limit metadata for >2*pi wrap folding
            lowers, uppers = None, None

    class _NativeCuRoboArmBackend:
        def _to_goal_tool_pose(self, target: Pose) -> Any:
            pos = torch.tensor([[list(target.position)]], device=device_cfg.device, dtype=device_cfg.dtype).reshape(1, 3)
            quat = torch.tensor([[list(target.quaternion)]], device=device_cfg.device, dtype=device_cfg.dtype).reshape(1, 4)
            return GoalToolPose.from_poses({tool_frame: CuRoboPose(position=pos, quaternion=quat)}, num_goalset=1)

        def _to_joint_state(self, joints: list[float]) -> Any:
            q = torch.tensor([joints], device=device_cfg.device, dtype=device_cfg.dtype)
            return JointState.from_position(q, joint_names=joint_names)

        def _extract_active_positions(self, js: Any) -> list[list[float]]:
            js_names = list(getattr(js, "joint_names", None) or joint_names)
            raw = js.position.reshape(-1, len(js_names))
            if js_names != joint_names:
                indices = [js_names.index(name) for name in joint_names]
                raw = raw[:, indices]
            return [[float(v) for v in row] for row in raw.detach().cpu().tolist()]

        def update_world(self, obstacles: Sequence[CuboidObstacle]) -> None:
            if obstacles:
                new_cuboids = [
                    Cuboid(name=str(item.name), dims=[float(v) for v in item.dims], pose=[float(v) for v in item.pose])
                    for item in obstacles
                ]
            else:
                new_cuboids = [
                    Cuboid(name="_evoab_sentinel", dims=[0.01, 0.01, 0.01], pose=[0.0, 0.0, -100.0, 1.0, 0.0, 0.0, 0.0])
                ]
            updated_scene = Scene(cuboid=new_cuboids)
            ik_solver.update_world(updated_scene)
            motion_planner.update_world(updated_scene)

        def fk(self, joints: list[float]) -> Pose:
            state = ik_solver.compute_kinematics(self._to_joint_state(joints))
            pos = state.tool_poses.position.reshape(-1, 3)[0].detach().cpu().tolist()
            quat = state.tool_poses.quaternion.reshape(-1, 4)[0].detach().cpu().tolist()
            return Pose(
                position=(float(pos[0]), float(pos[1]), float(pos[2])),
                quaternion=(float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])),
            )

        def solve_ik(self, seed_joints: list[float], target: Pose) -> ArmIKResult:
            goal = self._to_goal_tool_pose(target)
            current_state = self._to_joint_state(seed_joints)
            result = ik_solver.solve_pose(goal, current_state=current_state)
            ok = bool(result.success.any().item())
            pos_err = float(result.position_error.reshape(-1)[0].item()) if getattr(result, "position_error", None) is not None else None
            rot_err = float(result.rotation_error.reshape(-1)[0].item()) if getattr(result, "rotation_error", None) is not None else None
            if not ok:
                reason = _diagnose_curobo_ik_failure(
                    ik_solver,
                    goal,
                    current_state,
                    pos_tol=float(config.position_threshold_m),
                    rot_tol=float(config.rotation_threshold_rad),
                    self_collision_check=bool(config.self_collision_check),
                )
                return ArmIKResult(
                    success=False,
                    reason=reason,
                    position_error_m=pos_err,
                    rotation_error_rad=rot_err,
                )
            sol = self._extract_active_positions(result.js_solution)[0]
            folded = _fold_nearest_equivalent(sol, seed_joints, lowers, uppers)
            return ArmIKResult(
                success=True,
                joints=folded,
                position_error_m=pos_err,
                rotation_error_rad=rot_err,
            )

        def plan_single(self, start_joints: list[float], target: Pose) -> ArmPlanResult:
            t0 = time.monotonic()
            start_state = self._to_joint_state(start_joints)
            goal = self._to_goal_tool_pose(target)
            result = motion_planner.plan_pose(
                goal,
                start_state,
                max_attempts=config.max_plan_attempts,
                enable_graph_attempt=1,
            )
            ok = result is not None and result.success is not None and bool(result.success.any().item())
            if ok:
                plan = result.get_interpolated_plan()
                positions = self._extract_active_positions(plan)
                if positions and max(abs(b - a) for a, b in zip(start_joints, positions[-1])) > 4.8:
                    folded_goal = _fold_nearest_equivalent(positions[-1], start_joints, lowers, uppers)
                    if max(abs(b - a) for a, b in zip(start_joints, folded_goal)) < max(
                        abs(b - a) for a, b in zip(start_joints, positions[-1])
                    ) - 0.5:
                        cspace_res = motion_planner.plan_cspace(
                            self._to_joint_state(folded_goal),
                            start_state,
                            max_attempts=config.max_plan_attempts,
                            enable_graph_attempt=1,
                        )
                        if cspace_res is not None and cspace_res.success is not None and bool(cspace_res.success.any().item()):
                            positions = self._extract_active_positions(cspace_res.get_interpolated_plan())
                elapsed = time.monotonic() - t0
                dt = float(
                    getattr(
                        getattr(motion_planner, "trajopt_solver", None),
                        "config",
                        None,
                    ).interpolation_dt
                    if getattr(getattr(motion_planner, "trajopt_solver", None), "config", None) is not None
                    and hasattr(motion_planner.trajopt_solver.config, "interpolation_dt")
                    else config.interpolation_dt
                )
                return ArmPlanResult(
                    success=True,
                    trajectory=[[float(v) for v in row] for row in positions],
                    dt_s=dt,
                    planning_time_s=elapsed,
                )

            elapsed = time.monotonic() - t0
            raw_status = str(getattr(result, "status", "planning_failed")) if result is not None else "planning_failed"
            reason = _map_curobo_failure(raw_status)
            if reason == "planning_failed":
                ik_diag = self.solve_ik(start_joints, target)
                if not ik_diag.success and ik_diag.reason is not None:
                    reason = ik_diag.reason
            return ArmPlanResult(
                success=False,
                reason=reason,
                message=f"cuRobo MotionPlanner failed for arm {side!r}: {raw_status}",
                planning_time_s=elapsed,
            )

        def close(self) -> None:
            try:
                for obj in (motion_planner, ik_solver):
                    destroy = getattr(obj, "destroy", None)
                    if callable(destroy):
                        destroy()
            finally:
                if temp_urdf is not None:
                    temp_urdf.unlink(missing_ok=True)

    return _NativeCuRoboArmBackend()


def _build_curobo_unified_backend(config: CuRoboConfig) -> UnifiedPlannerBackend:
    """Construct a single unified multi-tool_frames cuRobo 2.0 backend over all configured arms."""
    assert config.robot_config_path is not None
    try:
        import torch
        from curobo.config_io import load_yaml
        from curobo.inverse_kinematics import InverseKinematics, InverseKinematicsCfg
        from curobo.motion_planner import MotionPlanner as CuRoboNativeMotionPlanner
        from curobo.motion_planner import MotionPlannerCfg
        from curobo.scene import Cuboid, Scene
        from curobo.types import DeviceCfg, GoalToolPose, JointState, Pose as CuRoboPose
    except ImportError as error:
        raise RuntimeError(
            "cuRobo motion planner requires NVIDIA CUDA, PyTorch, and cuRobo 2.0 installed on the robot host"
        ) from error

    torch_dtype = torch.float32 if config.dtype == "float32" else torch.float16
    device_cfg = DeviceCfg(device=torch.device(config.device), dtype=torch_dtype)

    robot_yaml = load_yaml(str(config.robot_config_path))
    robot_dict = dict(robot_yaml.get("robot_cfg", robot_yaml))
    kinematics_cfg = dict(robot_dict.get("kinematics", {}))

    if config.urdf_path is not None:
        kinematics_cfg["urdf_path"] = str(config.urdf_path)
    elif "urdf_path" in kinematics_cfg:
        raw_urdf = Path(str(kinematics_cfg["urdf_path"])).expanduser()
        if not raw_urdf.is_absolute():
            candidate = (config.robot_config_path.parent / raw_urdf).resolve()
            if candidate.is_file():
                kinematics_cfg["urdf_path"] = str(candidate)
    if config.base_link is not None:
        kinematics_cfg["base_link"] = config.base_link

    sides = tuple(config.arms.keys())
    yaml_tools = list(kinematics_cfg.get("tool_frames") or ())
    yaml_joints = list((kinematics_cfg.get("cspace") or {}).get("joint_names") or ())

    arm_ee_links: dict[str, str] = {}
    arm_joint_names: dict[str, list[str]] = {}
    for side, arm_cfg in config.arms.items():
        if arm_cfg.ee_link is not None:
            arm_ee_links[side] = arm_cfg.ee_link
        elif len(sides) == 1 and yaml_tools:
            arm_ee_links[side] = str(yaml_tools[0])
        else:
            raise ValueError(f"Arm {side!r} requires ee_link in unified multi-arm CuRoboConfig")

        if arm_cfg.joint_names is not None:
            arm_joint_names[side] = list(arm_cfg.joint_names)
        elif len(sides) == 1 and yaml_joints:
            arm_joint_names[side] = [str(j) for j in yaml_joints]
        else:
            raise ValueError(f"Arm {side!r} requires joint_names in unified multi-arm CuRoboConfig")

    ordered_tool_frames = [arm_ee_links[side] for side in sides]
    all_joint_names = [j for side in sides for j in arm_joint_names[side]]
    kinematics_cfg["tool_frames"] = ordered_tool_frames

    merged_limits: dict[str, tuple[float, float]] = {}
    if config.joint_limits:
        merged_limits.update({k: (float(v[0]), float(v[1])) for k, v in config.joint_limits.items()})
    for arm_cfg in config.arms.values():
        if arm_cfg.joint_limits:
            merged_limits.update({k: (float(v[0]), float(v[1])) for k, v in arm_cfg.joint_limits.items()})

    temp_urdf: Path | None = None
    if kinematics_cfg.get("urdf_path"):
        patched_urdf, temp_urdf = _sanitize_urdf_for_curobo(
            Path(str(kinematics_cfg["urdf_path"])),
            joint_limits=merged_limits or None,
        )
        kinematics_cfg["urdf_path"] = str(patched_urdf)

    urdf_path_resolved = Path(str(kinematics_cfg["urdf_path"])) if kinematics_cfg.get("urdf_path") else None
    urdf_bounds = _read_urdf_joint_bounds(urdf_path_resolved) if urdf_path_resolved is not None else {}
    kinematics_cfg["cspace"] = _remap_cspace_for_joints(
        kinematics_cfg.get("cspace"),
        all_joint_names,
        urdf_bounds,
    )

    _merge_extra_spheres(
        kinematics_cfg,
        config.extra_spheres,
        *(arm_cfg.extra_spheres for arm_cfg in config.arms.values()),
    )

    merged_locks: dict[str, float] = {}
    if kinematics_cfg.get("lock_joints"):
        merged_locks.update({k: float(v) for k, v in kinematics_cfg["lock_joints"].items()})
    if config.lock_joints:
        merged_locks.update({k: float(v) for k, v in config.lock_joints.items()})
    for arm_cfg in config.arms.values():
        if arm_cfg.lock_joints:
            merged_locks.update({k: float(v) for k, v in arm_cfg.lock_joints.items()})
    if merged_locks:
        if urdf_path_resolved is not None:
            target_links = [
                *ordered_tool_frames,
                *(kinematics_cfg.get("collision_link_names") or ()),
            ]
            filtered_locks = _filter_urdf_lock_joints(
                urdf_path_resolved,
                str(kinematics_cfg["base_link"]),
                target_links,
                merged_locks,
                active_joints=all_joint_names,
            )
        else:
            filtered_locks = {k: v for k, v in merged_locks.items() if k not in set(all_joint_names)}
        if filtered_locks:
            kinematics_cfg["lock_joints"] = filtered_locks
        else:
            kinematics_cfg.pop("lock_joints", None)

    robot_dict = {"robot_cfg": {**robot_dict, "kinematics": kinematics_cfg}}
    scene_model, obb_cache = _build_initial_curobo_scene(config, load_yaml, Cuboid, Scene)

    try:
        ik_cfg = InverseKinematicsCfg.create(
            robot=robot_dict,
            scene_model=scene_model,
            collision_cache=obb_cache,
            self_collision_check=config.self_collision_check,
            device_cfg=device_cfg,
            num_seeds=config.num_ik_seeds,
            position_tolerance=config.position_threshold_m,
            orientation_tolerance=config.rotation_threshold_rad,
            use_cuda_graph=config.use_cuda_graph,
        )
        ik_solver = InverseKinematics(ik_cfg)

        mp_cfg = MotionPlannerCfg.create(
            robot=robot_dict,
            scene_model=scene_model,
            collision_cache=obb_cache,
            self_collision_check=config.self_collision_check,
            device_cfg=device_cfg,
            num_ik_seeds=config.num_ik_seeds,
            num_trajopt_seeds=config.num_trajopt_seeds,
            position_tolerance=config.position_threshold_m,
            orientation_tolerance=config.rotation_threshold_rad,
            use_cuda_graph=config.use_cuda_graph,
        )
        if getattr(mp_cfg, "trajopt_solver_cfg", None) is not None and hasattr(mp_cfg.trajopt_solver_cfg, "interpolation_dt"):
            mp_cfg.trajopt_solver_cfg.interpolation_dt = float(config.interpolation_dt)
        motion_planner = CuRoboNativeMotionPlanner(mp_cfg)
        if config.warmup:
            motion_planner.warmup(enable_graph=True, num_warmup_iterations=2)
    except BaseException:
        if temp_urdf is not None:
            temp_urdf.unlink(missing_ok=True)
        raise

    solver_joints = list(ik_solver.joint_names)
    arm_indices: dict[str, list[int]] = {
        side: [solver_joints.index(j) for j in arm_joint_names[side]]
        for side in sides
    }
    lowers: list[float] | None = None
    uppers: list[float] | None = None
    kin_limits = getattr(getattr(ik_solver, "kinematics", None), "get_joint_limits", None)
    if callable(kin_limits):
        try:
            jl = kin_limits()
            lowers = jl.position[0].reshape(-1).detach().cpu().tolist()
            uppers = jl.position[1].reshape(-1).detach().cpu().tolist()
        except Exception:  # noqa: BLE001 - optional limit metadata for >2*pi wrap folding
            lowers, uppers = None, None

    # Pre-index sphere ownership by arm side so pinned-hold verification can check cross-arm sphere clearance.
    arm_sphere_indices: dict[str, list[int]] = {side: [] for side in sides}
    if urdf_path_resolved is not None and len(sides) > 1:
        subtree_by_side = {
            side: _urdf_subtree_links_for_joints(urdf_path_resolved, arm_joint_names[side])
            for side in sides
        }
        spheres_by_link = kinematics_cfg.get("collision_spheres") or {}
        collision_links = list(kinematics_cfg.get("collision_link_names") or list(spheres_by_link.keys()))
        kin_cfg_obj = getattr(getattr(ik_solver, "kinematics", None), "kinematics_config", None)
        link_idx_map = getattr(kin_cfg_obj, "link_name_to_idx_map", None)
        sphere_link_tensor = getattr(kin_cfg_obj, "link_sphere_idx_map", None)
        if isinstance(link_idx_map, Mapping) and sphere_link_tensor is not None:
            idx_to_link = {int(idx): str(name) for name, idx in link_idx_map.items()}
            sphere_links = [idx_to_link.get(int(i), "") for i in sphere_link_tensor.reshape(-1).detach().cpu().tolist()]
            for sp_idx, lname in enumerate(sphere_links):
                for side in sides:
                    if lname in subtree_by_side[side]:
                        arm_sphere_indices[side].append(sp_idx)
                        break
        else:
            cursor = 0
            for lname in collision_links:
                count = len(spheres_by_link.get(lname) or ())
                for side in sides:
                    if lname in subtree_by_side[side]:
                        arm_sphere_indices[side].extend(range(cursor, cursor + count))
                        break
                cursor += count

    class _NativeUnifiedCuRoboBackend:
        def _pack_joints(self, joints_by_side: Mapping[str, Sequence[float]]) -> list[float]:
            vec = [0.0] * len(solver_joints)
            for side in sides:
                q_side = joints_by_side[side]
                idxs = arm_indices[side]
                if len(q_side) != len(idxs):
                    raise ValueError(f"Arm {side!r} expected {len(idxs)} joints, got {len(q_side)}")
                for idx, val in zip(idxs, q_side):
                    vec[idx] = float(val)
            return vec

        def _unpack_joints(self, flat: Sequence[float]) -> dict[str, list[float]]:
            return {
                side: [float(flat[idx]) for idx in arm_indices[side]]
                for side in sides
            }

        def _to_joint_state(self, flat_joints: Sequence[float]) -> Any:
            q = torch.tensor([[float(v) for v in flat_joints]], device=device_cfg.device, dtype=device_cfg.dtype)
            return JointState.from_position(q, joint_names=solver_joints)

        def _extract_active_positions(self, js: Any) -> list[list[float]]:
            js_names = list(getattr(js, "joint_names", None) or solver_joints)
            raw = js.position.reshape(-1, len(js_names))
            if js_names != solver_joints:
                indices = [js_names.index(name) for name in solver_joints]
                raw = raw[:, indices]
            return [[float(v) for v in row] for row in raw.detach().cpu().tolist()]

        def _fk_flat(self, flat_joints: Sequence[float]) -> dict[str, Pose]:
            state = ik_solver.compute_kinematics(self._to_joint_state(flat_joints))
            frame_order = [str(f) for f in (getattr(state.tool_poses, "tool_frames", None) or ordered_tool_frames)]
            pos_all = state.tool_poses.position.reshape(len(frame_order), 3).detach().cpu().tolist()
            quat_all = state.tool_poses.quaternion.reshape(len(frame_order), 4).detach().cpu().tolist()
            out: dict[str, Pose] = {}
            for side in sides:
                f_idx = frame_order.index(arm_ee_links[side])
                pos = pos_all[f_idx]
                quat = quat_all[f_idx]
                out[side] = Pose(
                    position=(float(pos[0]), float(pos[1]), float(pos[2])),
                    quaternion=(float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])),
                )
            return out

        def _to_goal_tool_pose(
            self,
            reference_flat: Sequence[float],
            targets: Mapping[str, Pose],
        ) -> Any:
            full_poses: dict[str, Pose] = {}
            missing = [side for side in sides if side not in targets]
            ref_fk = self._fk_flat(reference_flat) if missing else {}
            for side in sides:
                full_poses[side] = targets[side] if side in targets else ref_fk[side]

            curobo_poses: dict[str, Any] = {}
            for side in sides:
                p = full_poses[side]
                pos = torch.tensor([[list(p.position)]], device=device_cfg.device, dtype=device_cfg.dtype).reshape(1, 3)
                quat = torch.tensor([[list(p.quaternion)]], device=device_cfg.device, dtype=device_cfg.dtype).reshape(1, 4)
                curobo_poses[arm_ee_links[side]] = CuRoboPose(position=pos, quaternion=quat)
            return GoalToolPose.from_poses(
                curobo_poses,
                ordered_tool_frames=list(ik_solver.tool_frames),
                num_goalset=1,
            )

        def _cross_arm_pinned_collision(
            self,
            pinned_rows: Sequence[Sequence[float]],
            moving_sides: Sequence[str],
            held_sides: Sequence[str],
        ) -> bool:
            if not config.self_collision_check:
                return False
            mov_idx = [i for s in moving_sides for i in arm_sphere_indices.get(s, ())]
            hld_idx = [i for s in held_sides for i in arm_sphere_indices.get(s, ())]
            if not mov_idx or not hld_idx:
                return False
            mov_t = torch.tensor(mov_idx, device=device_cfg.device, dtype=torch.long)
            hld_t = torch.tensor(hld_idx, device=device_cfg.device, dtype=torch.long)
            for row in pinned_rows:
                state = ik_solver.compute_kinematics(self._to_joint_state(row))
                spheres = getattr(state, "robot_spheres", None)
                if spheres is None:
                    return False
                sph = spheres.reshape(-1, 4)
                s_mov = sph[mov_t]
                s_hld = sph[hld_t]
                valid = (s_mov[:, 3:4] > 0.0) & (s_hld[:, 3].unsqueeze(0) > 0.0)
                if not bool(valid.any().item()):
                    continue
                dists = torch.cdist(s_mov[:, :3].float(), s_hld[:, :3].float())
                radii = s_mov[:, 3:4].float() + s_hld[:, 3].unsqueeze(0).float()
                clearance = torch.where(valid, dists - radii, torch.full_like(dists, 1.0))
                if float(clearance.min().item()) < 0.0:
                    return True
            return False

        def update_world(self, obstacles: Sequence[CuboidObstacle]) -> None:
            if obstacles:
                new_cuboids = [
                    Cuboid(name=str(item.name), dims=[float(v) for v in item.dims], pose=[float(v) for v in item.pose])
                    for item in obstacles
                ]
            else:
                new_cuboids = [
                    Cuboid(name="_evoab_sentinel", dims=[0.01, 0.01, 0.01], pose=[0.0, 0.0, -100.0, 1.0, 0.0, 0.0, 0.0])
                ]
            updated_scene = Scene(cuboid=new_cuboids)
            ik_solver.update_world(updated_scene)
            motion_planner.update_world(updated_scene)

        def fk(self, joints: Mapping[str, Sequence[float]]) -> dict[str, Pose]:
            return self._fk_flat(self._pack_joints(joints))

        def solve_ik(
            self,
            seed_joints: Mapping[str, Sequence[float]],
            targets: Mapping[str, Pose],
            *,
            held_sides: Collection[str] = (),
        ) -> MultiArmIKResult:
            seed_flat = self._pack_joints(seed_joints)
            goal = self._to_goal_tool_pose(seed_flat, targets)
            result = ik_solver.solve_pose(goal, current_state=self._to_joint_state(seed_flat))
            ok = bool(result.success.any().item())
            pos_err = float(result.position_error.reshape(-1)[0].item()) if getattr(result, "position_error", None) is not None else None
            rot_err = float(result.rotation_error.reshape(-1)[0].item()) if getattr(result, "rotation_error", None) is not None else None
            moving_sides = [s for s in sides if s in targets and s not in held_sides]
            primary_arm = moving_sides[0] if moving_sides else sides[0]
            if not ok:
                reason = _diagnose_curobo_ik_failure(
                    ik_solver,
                    goal,
                    self._to_joint_state(seed_flat),
                    pos_tol=float(config.position_threshold_m),
                    rot_tol=float(config.rotation_threshold_rad),
                    self_collision_check=bool(config.self_collision_check),
                )
                return MultiArmIKResult(
                    success=False,
                    reason=reason,
                    arm=primary_arm,
                    position_error_m=pos_err,
                    rotation_error_rad=rot_err,
                )
            sol = self._extract_active_positions(result.js_solution)[0]
            folded = _fold_nearest_equivalent(sol, seed_flat, lowers, uppers)
            held_list = [s for s in sides if s in held_sides]
            if held_list:
                held_drift = max(
                    (abs(folded[idx] - seed_flat[idx]) for s in held_list for idx in arm_indices[s]),
                    default=0.0,
                )
                for s in held_list:
                    for idx in arm_indices[s]:
                        folded[idx] = seed_flat[idx]
                if held_drift > 1e-3 and self._cross_arm_pinned_collision([folded], moving_sides, held_list):
                    return MultiArmIKResult(
                        success=False,
                        reason="self_collision",
                        arm=primary_arm,
                        position_error_m=pos_err,
                        rotation_error_rad=rot_err,
                    )
            return MultiArmIKResult(
                success=True,
                joints=self._unpack_joints(folded),
                position_error_m=pos_err,
                rotation_error_rad=rot_err,
            )

        def plan_multi(
            self,
            start_joints: Mapping[str, Sequence[float]],
            targets: Mapping[str, Pose],
            *,
            held_sides: Collection[str] = (),
        ) -> MultiArmPlanResult:
            t0 = time.monotonic()
            start_flat = self._pack_joints(start_joints)
            start_state = self._to_joint_state(start_flat)
            goal = self._to_goal_tool_pose(start_flat, targets)
            moving_sides = [s for s in sides if s in targets and s not in held_sides]
            held_list = [s for s in sides if s in held_sides]
            primary_arm = moving_sides[0] if moving_sides else sides[0]

            result = motion_planner.plan_pose(
                goal,
                start_state,
                max_attempts=config.max_plan_attempts,
                enable_graph_attempt=1,
            )
            ok = result is not None and result.success is not None and bool(result.success.any().item())
            if ok:
                plan = result.get_interpolated_plan()
                positions = self._extract_active_positions(plan)
                if positions and max(abs(b - a) for a, b in zip(start_flat, positions[-1])) > 4.8:
                    folded_goal = _fold_nearest_equivalent(positions[-1], start_flat, lowers, uppers)
                    for s in held_list:
                        for idx in arm_indices[s]:
                            folded_goal[idx] = start_flat[idx]
                    if max(abs(b - a) for a, b in zip(start_flat, folded_goal)) < max(
                        abs(b - a) for a, b in zip(start_flat, positions[-1])
                    ) - 0.5:
                        cspace_res = motion_planner.plan_cspace(
                            self._to_joint_state(folded_goal),
                            start_state,
                            max_attempts=config.max_plan_attempts,
                            enable_graph_attempt=1,
                        )
                        if cspace_res is not None and cspace_res.success is not None and bool(cspace_res.success.any().item()):
                            positions = self._extract_active_positions(cspace_res.get_interpolated_plan())

                if held_list and positions:
                    held_drift = max(
                        (abs(row[idx] - start_flat[idx]) for row in positions for s in held_list for idx in arm_indices[s]),
                        default=0.0,
                    )
                    for row in positions:
                        for s in held_list:
                            for idx in arm_indices[s]:
                                row[idx] = start_flat[idx]
                    if held_drift > 1e-3 and self._cross_arm_pinned_collision(positions, moving_sides, held_list):
                        elapsed = time.monotonic() - t0
                        return MultiArmPlanResult(
                            success=False,
                            reason="self_collision",
                            arm=primary_arm,
                            message=f"cuRobo trajectory for {moving_sides} collides with stationary held arm {held_list}",
                            planning_time_s=elapsed,
                        )

                elapsed = time.monotonic() - t0
                dt = float(
                    getattr(
                        getattr(motion_planner, "trajopt_solver", None),
                        "config",
                        None,
                    ).interpolation_dt
                    if getattr(getattr(motion_planner, "trajopt_solver", None), "config", None) is not None
                    and hasattr(motion_planner.trajopt_solver.config, "interpolation_dt")
                    else config.interpolation_dt
                )
                return MultiArmPlanResult(
                    success=True,
                    trajectory=[self._unpack_joints(row) for row in positions],
                    dt_s=dt,
                    planning_time_s=elapsed,
                )

            elapsed = time.monotonic() - t0
            raw_status = str(getattr(result, "status", "planning_failed")) if result is not None else "planning_failed"
            reason = _map_curobo_failure(raw_status)
            if reason == "planning_failed":
                ik_diag = self.solve_ik(start_joints, targets, held_sides=held_list)
                if not ik_diag.success and ik_diag.reason is not None:
                    reason = ik_diag.reason
            return MultiArmPlanResult(
                success=False,
                reason=reason,
                arm=primary_arm,
                message=f"cuRobo unified MotionPlanner failed for arms {moving_sides}: {raw_status}",
                planning_time_s=elapsed,
            )

        def close(self) -> None:
            try:
                for obj in (motion_planner, ik_solver):
                    destroy = getattr(obj, "destroy", None)
                    if callable(destroy):
                        destroy()
            finally:
                if temp_urdf is not None:
                    temp_urdf.unlink(missing_ok=True)

    return _NativeUnifiedCuRoboBackend()


def _subdivide_joint_trajectory(
    start_joints: list[float],
    trajectory: Sequence[Sequence[float]],
    max_joint_step_rad: float | None,
) -> list[list[float]]:
    """Ensure every consecutive joint transition respects ``max_joint_step_rad``."""
    points = [[float(v) for v in row] for row in trajectory]
    if not points:
        return [list(start_joints)]
    if max_joint_step_rad is None:
        return points
    limit = max_joint_step_rad * (1.0 - 1e-6)
    refined: list[list[float]] = []
    prev = [float(v) for v in start_joints]
    for target in points:
        max_delta = max((abs(b - a) for a, b in zip(prev, target)), default=0.0)
        if max_delta <= limit:
            refined.append(target)
        else:
            segments = max(2, math.ceil(max_delta / limit))
            for step in range(1, segments + 1):
                alpha = step / segments
                refined.append([a + (b - a) * alpha for a, b in zip(prev, target)])
        prev = target
    return refined


def _subdivide_multi_arm_trajectory(
    start_joints: Mapping[str, Sequence[float]],
    trajectory: Sequence[Mapping[str, Sequence[float]]],
    all_sides: Sequence[str],
    max_joint_step_rad: float | None,
    *,
    held_sides: Collection[str] = (),
) -> list[dict[str, list[float]]]:
    """Subdivide a multi-arm trajectory in lockstep so inter-arm timing stays exact."""
    held_set = set(held_sides)
    pinned_holds = {side: [float(v) for v in start_joints[side]] for side in held_set}
    if not trajectory:
        return [{side: [float(v) for v in start_joints[side]] for side in all_sides}]
    points = [
        {
            side: (list(pinned_holds[side]) if side in held_set else [float(v) for v in frame[side]])
            for side in all_sides
        }
        for frame in trajectory
    ]
    if max_joint_step_rad is None:
        return points
    limit = max_joint_step_rad * (1.0 - 1e-6)
    refined: list[dict[str, list[float]]] = []
    prev = {side: [float(v) for v in start_joints[side]] for side in all_sides}
    for target in points:
        max_delta = max(
            (
                abs(b - a)
                for side in all_sides
                if side not in held_set
                for a, b in zip(prev[side], target[side])
            ),
            default=0.0,
        )
        if max_delta <= limit:
            refined.append(target)
        else:
            segments = max(2, math.ceil(max_delta / limit))
            for step in range(1, segments + 1):
                alpha = step / segments
                refined.append({
                    side: (
                        list(pinned_holds[side])
                        if side in held_set
                        else [a + (b - a) * alpha for a, b in zip(prev[side], target[side])]
                    )
                    for side in all_sides
                })
        prev = target
    return refined


def _synchronize_arm_trajectories(
    per_arm: dict[str, list[list[float]]],
    held_joints: dict[str, list[float]],
    all_sides: Sequence[str],
) -> list[dict[str, list[float]]]:
    """Pad shorter arm trajectories with their final waypoint so all arms stay aligned."""
    total_steps = max((len(traj) for traj in per_arm.values()), default=1)
    waypoints: list[dict[str, list[float]]] = []
    for idx in range(total_steps):
        frame: dict[str, list[float]] = {}
        for side in all_sides:
            if side in per_arm:
                traj = per_arm[side]
                frame[side] = list(traj[min(idx, len(traj) - 1)])
            else:
                frame[side] = list(held_joints[side])
        waypoints.append(frame)
    return waypoints


_ALLOWED_POSE_PATH_REASONS = {
    "ik_no_solution",
    "joint_limits",
    "joint_jump_rejected",
    "singular_configuration",
    "self_collision",
    "obstacle_collision",
}


class CuRoboMotionPlanner:
    """Shared Plane C cuRobo 2.0 KinematicsModel + MotionPlanner plugin.

    Supports both unified multi-``tool_frames`` models (joint multi-arm IK,
    trajectory optimization, and native inter-arm self-collision checking) and
    independent per-arm models, including rigid ``tool_pose_offset`` tip frames
    and live mobile/articulated ``base_pose`` + ``update_world`` updates,
    without changing any agent tools or affecting robots that do not enable a planner.
    """

    def __init__(
        self,
        config: CuRoboConfig,
        *,
        backend_factory: Callable[[str, CuRoboArmConfig, CuRoboConfig], ArmPlannerBackend] | None = None,
        unified_backend_factory: Callable[[CuRoboConfig], UnifiedPlannerBackend] | None = None,
    ) -> None:
        self.config = config
        self.sides = tuple(config.arms)
        self._unified_backend: UnifiedPlannerBackend | None = None
        self._backends: dict[str, ArmPlannerBackend] = {}
        if unified_backend_factory is not None or (config.is_unified and backend_factory is None):
            u_factory = unified_backend_factory or _build_curobo_unified_backend
            self._unified_backend = u_factory(config)
        else:
            factory = backend_factory or _build_curobo_arm_backend
            self._backends = {
                side: factory(side, arm_cfg, config) for side, arm_cfg in config.arms.items()
            }
        self._tool_offsets: dict[str, Pose | None] = {
            side: arm_cfg.tool_pose_offset for side, arm_cfg in config.arms.items()
        }
        self._tool_offsets_inv: dict[str, Pose | None] = {
            side: (pose_inverse(arm_cfg.tool_pose_offset) if arm_cfg.tool_pose_offset is not None else None)
            for side, arm_cfg in config.arms.items()
        }
        self._base_poses: dict[str, Pose | None] = {side: None for side in self.sides}

    @property
    def is_unified(self) -> bool:
        """Return True when backed by a single unified multi-tool_frames cuRobo model."""
        return self._unified_backend is not None

    def set_base_pose(self, base_pose: Pose | Mapping[str, Pose] | None) -> None:
        """Update the control-frame pose of each arm's configured ``base_link``."""
        if base_pose is None or isinstance(base_pose, Pose):
            self._base_poses = {side: base_pose for side in self.sides}
            return
        if self._unified_backend is not None and len(self.sides) > 1:
            unique = {
                (
                    tuple(round(float(v), 9) for v in p.position),
                    tuple(round(float(v), 9) for v in _normalize_quat(tuple(float(v) for v in p.quaternion))),
                )
                for p in base_pose.values()
                if p is not None
            }
            if len(unique) > 1 or set(base_pose) != set(self.sides):
                raise ValueError(
                    "Unified multi-arm cuRobo models share one root base_link; pass a single Pose "
                    "to set_base_pose and declare per-arm mounts in the unified URDF"
                )
        if not set(base_pose) <= set(self.sides):
            raise ValueError(f"Base pose keys {sorted(base_pose)} must be a subset of {self.sides}")
        for side in self.sides:
            self._base_poses[side] = base_pose.get(side)

    def _arm_base_pose(self, side: str, override: Pose | Mapping[str, Pose] | None) -> Pose | None:
        if override is None:
            return self._base_poses[side]
        if isinstance(override, Pose):
            return override
        return override.get(side, self._base_poses[side])

    def _from_backend_pose(self, side: str, ee_pose_in_base: Pose, *, base_pose: Pose | None) -> Pose:
        pose = ee_pose_in_base
        offset = self._tool_offsets[side]
        if offset is not None:
            pose = pose_compose(pose, offset)
        if base_pose is not None:
            pose = pose_compose(base_pose, pose)
        return pose

    def _to_backend_target(self, side: str, target_in_control: Pose, *, base_pose: Pose | None) -> Pose:
        pose = target_in_control
        if base_pose is not None:
            pose = pose_compose(pose_inverse(base_pose), pose)
        inv_offset = self._tool_offsets_inv[side]
        if inv_offset is not None:
            pose = pose_compose(pose, inv_offset)
        return pose

    def update_world(
        self,
        cuboids: Sequence[CuboidObstacle],
        *,
        base_pose: Pose | Mapping[str, Pose] | None = None,
    ) -> None:
        """Update world obstacles (transformed into ``base_link`` coordinates if ``base_pose`` is active)."""
        if base_pose is not None:
            self.set_base_pose(base_pose)
        if self._unified_backend is not None:
            updater = getattr(self._unified_backend, "update_world", None)
            if callable(updater):
                shared_base = self._arm_base_pose(self.sides[0], base_pose)
                local_cuboids = (
                    [item.in_base_frame(shared_base) for item in cuboids]
                    if shared_base is not None
                    else list(cuboids)
                )
                updater(local_cuboids)
            return
        for side, backend in self._backends.items():
            updater = getattr(backend, "update_world", None)
            if not callable(updater):
                continue
            arm_base = self._arm_base_pose(side, base_pose)
            local_cuboids = (
                [item.in_base_frame(arm_base) for item in cuboids]
                if arm_base is not None
                else list(cuboids)
            )
            updater(local_cuboids)

    def fk(
        self,
        joints: dict[str, list[float]],
        *,
        base_pose: Pose | Mapping[str, Pose] | None = None,
    ) -> dict[str, Pose]:
        if set(joints) != set(self.sides):
            raise ValueError(f"Expected joints for {self.sides}")
        if self._unified_backend is not None:
            raw = self._unified_backend.fk({side: list(joints[side]) for side in self.sides})
            return {
                side: self._from_backend_pose(
                    side,
                    raw[side],
                    base_pose=self._arm_base_pose(side, base_pose),
                )
                for side in self.sides
            }
        return {
            side: self._from_backend_pose(
                side,
                self._backends[side].fk(list(joints[side])),
                base_pose=self._arm_base_pose(side, base_pose),
            )
            for side in self.sides
        }

    def solve_step(
        self,
        joints: dict[str, list[float]],
        targets: dict[str, Pose],
        *,
        base_pose: Pose | Mapping[str, Pose] | None = None,
    ) -> dict[str, list[float]]:
        if not set(targets) <= set(self.sides):
            raise ValueError(f"Target arms must be a subset of {self.sides}")
        if self._unified_backend is not None:
            if set(joints) != set(self.sides):
                raise ValueError(f"Expected joints for {self.sides}")
            backend_targets = {
                side: self._to_backend_target(side, pose, base_pose=self._arm_base_pose(side, base_pose))
                for side, pose in targets.items()
            }
            held_sides = [side for side in self.sides if side not in targets]
            res = self._unified_backend.solve_ik(
                {side: list(joints[side]) for side in self.sides},
                backend_targets,
                held_sides=held_sides,
            )
            if not res.success or res.joints is None:
                failed_arm = res.arm or next(iter(targets))
                raise ValueError(f"cuRobo IK failed for arm {failed_arm!r}: {res.reason or 'ik_no_solution'}")
            return {side: list(res.joints[side]) for side in targets}

        solved: dict[str, list[float]] = {}
        for side, pose in targets.items():
            arm_base = self._arm_base_pose(side, base_pose)
            backend_target = self._to_backend_target(side, pose, base_pose=arm_base)
            result = self._backends[side].solve_ik(list(joints[side]), backend_target)
            if not result.success or result.joints is None:
                raise ValueError(f"cuRobo IK failed for arm {side!r}: {result.reason or 'ik_no_solution'}")
            solved[side] = list(result.joints)
        return solved

    def check_joint_pose_path(
        self,
        joints: dict[str, list[float]],
        waypoints: list[dict[str, Pose]],
        *,
        base_pose: Pose | Mapping[str, Pose] | None = None,
    ) -> PosePathFailure | None:
        if set(joints) != set(self.sides):
            raise ValueError(f"Expected joints for {self.sides}")
        current = {side: list(joints[side]) for side in self.sides}
        for index, waypoint in enumerate(waypoints):
            if set(waypoint) != set(self.sides):
                raise ValueError(f"Waypoint {index} must contain all configured arms {self.sides}")
            if self._unified_backend is not None:
                backend_targets = {
                    side: self._to_backend_target(side, waypoint[side], base_pose=self._arm_base_pose(side, base_pose))
                    for side in self.sides
                }
                res = self._unified_backend.solve_ik(current, backend_targets)
                if not res.success or res.joints is None:
                    reason = res.reason or "ik_no_solution"
                    if reason not in _ALLOWED_POSE_PATH_REASONS:
                        reason = "ik_no_solution"
                    return PosePathFailure(
                        arm=res.arm or self.sides[0],
                        waypoint_index=index,
                        reason=reason,
                    )
                current = {side: list(res.joints[side]) for side in self.sides}
                continue

            for side in self.sides:
                arm_base = self._arm_base_pose(side, base_pose)
                backend_target = self._to_backend_target(side, waypoint[side], base_pose=arm_base)
                result = self._backends[side].solve_ik(current[side], backend_target)
                if not result.success or result.joints is None:
                    reason = result.reason or "ik_no_solution"
                    if reason not in _ALLOWED_POSE_PATH_REASONS:
                        reason = "ik_no_solution"
                    return PosePathFailure(
                        arm=side,
                        waypoint_index=index,
                        reason=reason,
                    )
                current[side] = list(result.joints)
        return None

    def plan_path(
        self,
        current_joints: dict[str, list[float]],
        targets: dict[str, Pose],
        *,
        held_joints: dict[str, list[float]] | None = None,
        max_joint_step_rad: float | None = None,
        base_pose: Pose | Mapping[str, Pose] | None = None,
    ) -> PlannedPath | PlanningFailure:
        if not targets:
            raise ValueError("plan_path requires at least one moving arm target")
        if not set(targets) <= set(self.sides):
            raise ValueError(f"Target arms must be a subset of {self.sides}")

        held = {
            side: list((held_joints or {}).get(side, current_joints[side]))
            for side in self.sides
            if side not in targets
        }

        if self._unified_backend is not None:
            start_all = {
                side: (list(current_joints[side]) if side in targets else list(held[side]))
                for side in self.sides
            }
            backend_targets = {
                side: self._to_backend_target(side, pose, base_pose=self._arm_base_pose(side, base_pose))
                for side, pose in targets.items()
            }
            res = self._unified_backend.plan_multi(
                start_all,
                backend_targets,
                held_sides=tuple(held),
            )
            if not res.success or not res.trajectory:
                failed_arm = res.arm or next(iter(targets))
                return PlanningFailure(
                    reason=res.reason or "planning_failed",
                    arm=failed_arm,
                    message=res.message or f"cuRobo unified planner failed for arm {failed_arm!r}",
                    diagnostics={
                        "planner": "curobo",
                        "mode": "unified_multi_arm",
                        "planning_time_s": round(res.planning_time_s, 4) if res.planning_time_s is not None else None,
                    },
                )
            waypoints = _subdivide_multi_arm_trajectory(
                start_all,
                res.trajectory,
                self.sides,
                max_joint_step_rad,
                held_sides=tuple(held),
            )
            dt_s = float(res.dt_s) if res.dt_s is not None else float(self.config.interpolation_dt)
            per_arm_diag = {
                side: {
                    "raw_waypoints": len(res.trajectory),
                    "dispatched_waypoints": len(waypoints),
                    **(
                        {"planning_time_s": round(res.planning_time_s, 4)}
                        if res.planning_time_s is not None
                        else {}
                    ),
                }
                for side in targets
            }
            return PlannedPath(
                waypoints=waypoints,
                dt_s=dt_s,
                diagnostics={
                    "planner": "curobo",
                    "mode": "unified_multi_arm",
                    "num_waypoints": len(waypoints),
                    "arms": per_arm_diag,
                },
            )

        per_arm: dict[str, list[list[float]]] = {}
        arm_diagnostics: dict[str, dict[str, Any]] = {}
        dt_values: list[float] = []

        for side, pose in targets.items():
            start_q = list(current_joints[side])
            arm_base = self._arm_base_pose(side, base_pose)
            backend_target = self._to_backend_target(side, pose, base_pose=arm_base)
            result = self._backends[side].plan_single(start_q, backend_target)
            if not result.success or not result.trajectory:
                return PlanningFailure(
                    reason=result.reason or "planning_failed",
                    arm=side,
                    message=result.message or f"cuRobo failed to plan trajectory for arm {side!r}",
                    diagnostics={
                        "planner": "curobo",
                        "planning_time_s": round(result.planning_time_s, 4) if result.planning_time_s is not None else None,
                    },
                )
            refined = _subdivide_joint_trajectory(start_q, result.trajectory, max_joint_step_rad)
            per_arm[side] = refined
            if result.dt_s is not None:
                dt_values.append(result.dt_s)
            arm_diagnostics[side] = {
                "raw_waypoints": len(result.trajectory),
                "dispatched_waypoints": len(refined),
                **({"planning_time_s": round(result.planning_time_s, 4)} if result.planning_time_s is not None else {}),
            }

        waypoints = _synchronize_arm_trajectories(per_arm, held, self.sides)
        dt_s = min(dt_values) if dt_values else float(self.config.interpolation_dt)
        return PlannedPath(
            waypoints=waypoints,
            dt_s=dt_s,
            diagnostics={
                "planner": "curobo",
                "num_waypoints": len(waypoints),
                "arms": arm_diagnostics,
            },
        )

    def close(self) -> None:
        if self._unified_backend is not None:
            try:
                self._unified_backend.close()
            except Exception:  # noqa: BLE001 - ensure clean teardown
                pass
        for backend in self._backends.values():
            try:
                backend.close()
            except Exception:  # noqa: BLE001 - close remaining arm backends cleanly
                pass

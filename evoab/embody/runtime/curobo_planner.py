"""Optional GPU-parallel cuRobo multi-seed IK and collision-free trajectory planner.

Implements both ``KinematicsModel`` and ``MotionPlanner`` for Plane C
(``RobotEpisodeAdapter``) as well as simulated embodiment adapters. Native
``torch`` and ``curobo`` dependencies are imported lazily only when a real
cuRobo backend is instantiated, so offline CLI validation and non-GPU robots
never require CUDA or cuRobo.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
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
    # t = 2 * cross(q_xyz, v)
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
    """Per-arm cuRobo robot configuration (URDF, collision spheres YAML, links, offsets)."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    robot_config_path: Path
    urdf_path: Path | None = None
    base_link: str | None = None
    ee_link: str | None = None
    joint_names: list[str] | None = None
    lock_joints: dict[str, FiniteFloat] | None = None
    tool_pose_offset: Pose | None = None

    def resolve_paths(self, base_dir: Path) -> CuRoboArmConfig:
        updates: dict[str, Any] = {}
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
    """Configuration for the optional Plane C cuRobo IK + MotionGen planner."""

    model_config = ConfigDict(extra="forbid", frozen=True)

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

    @model_validator(mode="after")
    def _validate(self):
        if any(extent <= 0 for extent in self.table_extent_xy_m):
            raise ValueError("table_extent_xy_m must contain positive extents")
        return self

    def resolve_paths(self, base_dir: Path) -> CuRoboConfig:
        resolved_arms = {side: arm.resolve_paths(base_dir) for side, arm in self.arms.items()}
        world_cfg = self.world_config_path
        if world_cfg is not None:
            expanded = world_cfg.expanduser()
            world_cfg = expanded if expanded.is_absolute() else (base_dir / expanded).resolve()
        return self.model_copy(update={"arms": resolved_arms, "world_config_path": world_cfg})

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


class ArmPlannerBackend(Protocol):
    """Per-arm backend interface separating cuRobo native calls from Plane C orchestration."""

    def fk(self, joints: list[float]) -> Pose: ...
    def solve_ik(self, seed_joints: list[float], target: Pose) -> ArmIKResult: ...
    def plan_single(self, start_joints: list[float], target: Pose) -> ArmPlanResult: ...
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


def _sanitize_urdf_for_curobo(urdf_path: Path, default_velocity: float = 3.14) -> tuple[Path, Path | None]:
    """Return a cuRobo-compatible URDF path, fixing CAD-exported ``velocity="0"`` active joints in a temp copy."""
    if not urdf_path.is_file():
        return urdf_path, None
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    positive_vel: dict[str, str] = {}
    positive_eff: dict[str, str] = {}
    needs_patch = False
    for joint in root.findall("joint"):
        if joint.attrib.get("type") == "fixed":
            continue
        limit = joint.find("limit")
        if limit is None:
            continue
        name = joint.attrib.get("name", "")
        vel = float(limit.attrib.get("velocity", "0") or 0.0)
        eff = float(limit.attrib.get("effort", "0") or 0.0)
        if vel > 0.0:
            positive_vel[name] = limit.attrib["velocity"]
        else:
            needs_patch = True
        if eff > 0.0:
            positive_eff[name] = limit.attrib["effort"]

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
) -> dict[str, float]:
    """Keep only non-fixed lock_joints that appear in the URDF kinematic subtree from base_link."""
    if not lock_joints or not urdf_path.is_file():
        return dict(lock_joints)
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
    return {name: float(val) for name, val in lock_joints.items() if name in subtree_active_joints}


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


def _build_curobo_arm_backend(side: str, arm_cfg: CuRoboArmConfig, config: CuRoboConfig) -> ArmPlannerBackend:
    """Lazily import torch and cuRobo 2.0 and construct a GPU-backed arm backend."""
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
    if arm_cfg.joint_names is not None:
        cspace = dict(kinematics_cfg.get("cspace", {}))
        cspace["joint_names"] = list(arm_cfg.joint_names)
        kinematics_cfg["cspace"] = cspace
    if arm_cfg.lock_joints is not None:
        kinematics_cfg["lock_joints"] = {k: float(v) for k, v in arm_cfg.lock_joints.items()}
    if kinematics_cfg.get("lock_joints") and kinematics_cfg.get("urdf_path"):
        target_links = [
            *(kinematics_cfg.get("tool_frames") or ()),
            *(kinematics_cfg.get("collision_link_names") or ()),
        ]
        filtered_locks = _filter_urdf_lock_joints(
            Path(str(kinematics_cfg["urdf_path"])),
            str(kinematics_cfg["base_link"]),
            target_links,
            kinematics_cfg["lock_joints"],
        )
        if filtered_locks:
            kinematics_cfg["lock_joints"] = filtered_locks
        else:
            kinematics_cfg.pop("lock_joints", None)
    temp_urdf: Path | None = None
    if kinematics_cfg.get("urdf_path"):
        patched_urdf, temp_urdf = _sanitize_urdf_for_curobo(Path(str(kinematics_cfg["urdf_path"])))
        kinematics_cfg["urdf_path"] = str(patched_urdf)
    robot_dict = {"robot_cfg": {**robot_dict, "kinematics": kinematics_cfg}}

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
                reason = "ik_no_solution"
                metrics = getattr(result, "metrics", None)
                if metrics is not None:
                    sc = getattr(metrics, "self_collision_cost", None)
                    wc = getattr(metrics, "primitive_collision_cost", None)
                    if sc is not None and float(sc.min().item()) > 0.0:
                        reason = "self_collision"
                    elif wc is not None and float(wc.min().item()) > 0.0:
                        reason = "obstacle_collision"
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
                # Guard against unnecessary +2*pi wrap on wide-limit URDF joints by replanning in C-space to the folded IK target.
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
                # Fall back to IK diagnostics to distinguish collision vs unreachable.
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


class CuRoboMotionPlanner:
    """Shared Plane C cuRobo KinematicsModel + MotionPlanner plugin.

    Supports both Tier A (multi-seed GPU IK via ``solve_step`` /
    ``check_joint_pose_path``) and Tier B (whole-path collision-free trajectory
    planning via ``plan_path``), including rigid ``tool_pose_offset`` tip frames
    and live mobile/articulated ``base_pose`` + ``update_world`` updates,
    without changing any agent tools or affecting robots that do not enable a planner.
    """

    def __init__(
        self,
        config: CuRoboConfig,
        *,
        backend_factory: Callable[[str, CuRoboArmConfig, CuRoboConfig], ArmPlannerBackend] | None = None,
    ) -> None:
        self.config = config
        self.sides = tuple(config.arms)
        factory = backend_factory or _build_curobo_arm_backend
        self._backends: dict[str, ArmPlannerBackend] = {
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

    def set_base_pose(self, base_pose: Pose | Mapping[str, Pose] | None) -> None:
        """Update the control-frame pose of each arm's configured ``base_link``."""
        if base_pose is None or isinstance(base_pose, Pose):
            self._base_poses = {side: base_pose for side in self.sides}
            return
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
        """Update world obstacles (transformed into each arm's ``base_link`` frame if ``base_pose`` is active)."""
        if base_pose is not None:
            self.set_base_pose(base_pose)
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
            for side in self.sides:
                arm_base = self._arm_base_pose(side, base_pose)
                backend_target = self._to_backend_target(side, waypoint[side], base_pose=arm_base)
                result = self._backends[side].solve_ik(current[side], backend_target)
                if not result.success or result.joints is None:
                    reason = result.reason or "ik_no_solution"
                    if reason not in {
                        "ik_no_solution",
                        "joint_limits",
                        "joint_jump_rejected",
                        "singular_configuration",
                        "self_collision",
                        "obstacle_collision",
                    }:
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
        for backend in self._backends.values():
            try:
                backend.close()
            except Exception:  # noqa: BLE001 - close remaining arm backends cleanly
                pass

"""Universal multi-arm URDF composer and headless cuRobo 2.0 YAML builder.

Provides two reusable configuration pipelines for arbitrary robot embodiments:
1. ``compose_multi_arm_urdf`` / ``compose_multi_arm_curobo_cfg``: pure-Python
   utilities that mount N instances of a single-arm URDF onto a shared root
   frame (such as ``world_base_link``) with calibrated SE(3) transforms and
   optional joint-limit overrides, and compose a unified multi-``tool_frames``
   cuRobo 2.0 configuration without writing embodiment-specific kinematics or
   collision code.
2. ``build_curobo_robot_yaml``: headless wrapper around NVIDIA cuRobo 2.0's
   ``RobotBuilder`` (mesh sphere fitting + Monte-Carlo self-collision matrix
   sampling) that runs on headless GPU servers without ``viser`` GUI dependencies.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import copy
from dataclasses import dataclass
import math
from pathlib import Path
import sys
import types
from typing import Any
import xml.etree.ElementTree as ET

from pydantic import BaseModel, ConfigDict, Field, model_validator
import yaml

from evoab.envs.protocol.contracts import FiniteFloat, Pose

from .curobo_planner import (
    _merge_extra_spheres,
    _normalize_quat,
    _read_urdf_joint_bounds,
    _remap_cspace_for_joints,
    _sanitize_urdf_for_curobo,
    _validate_extra_spheres_map,
    _validate_joint_limits_map,
)


def pose_from_matrix(matrix: Sequence[Sequence[float]]) -> Pose:
    """Convert a rigid 4x4 (or 3x4) homogeneous transform matrix into a ``Pose`` (WXYZ quaternion)."""
    if len(matrix) not in (3, 4) or any(len(row) != 4 for row in matrix):
        raise ValueError("Expected a 4x4 or 3x4 homogeneous transform matrix")
    if len(matrix) == 4 and (
        abs(float(matrix[3][0])) > 1e-6
        or abs(float(matrix[3][1])) > 1e-6
        or abs(float(matrix[3][2])) > 1e-6
        or abs(float(matrix[3][3]) - 1.0) > 1e-6
    ):
        raise ValueError("Homogeneous transform bottom row must be [0, 0, 0, 1]")

    r00, r01, r02, tx = (float(v) for v in matrix[0])
    r10, r11, r12, ty = (float(v) for v in matrix[1])
    r20, r21, r22, tz = (float(v) for v in matrix[2])

    # Check orthonormality and det(R) = +1 within practical calibration tolerance.
    det = (
        r00 * (r11 * r22 - r12 * r21)
        - r01 * (r10 * r22 - r12 * r20)
        + r02 * (r10 * r21 - r11 * r20)
    )
    if abs(det - 1.0) > 1e-2:
        raise ValueError(f"Transform rotation matrix must be proper orthogonal (det={det:.6f})")

    trace = r00 + r11 + r22
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (r21 - r12) / s
        y = (r02 - r20) / s
        z = (r10 - r01) / s
    elif r00 > r11 and r00 > r22:
        s = math.sqrt(1.0 + r00 - r11 - r22) * 2.0
        w = (r21 - r12) / s
        x = 0.25 * s
        y = (r01 + r10) / s
        z = (r02 + r20) / s
    elif r11 > r22:
        s = math.sqrt(1.0 + r11 - r00 - r22) * 2.0
        w = (r02 - r20) / s
        x = (r01 + r10) / s
        y = 0.25 * s
        z = (r12 + r21) / s
    else:
        s = math.sqrt(1.0 + r22 - r00 - r11) * 2.0
        w = (r10 - r01) / s
        x = (r02 + r20) / s
        y = (r12 + r21) / s
        z = 0.25 * s

    return Pose(
        position=(tx, ty, tz),
        quaternion=_normalize_quat((w, x, y, z)),
    )


def pose_to_urdf_origin(pose: Pose) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Convert ``Pose`` into URDF ``(xyz, rpy)`` using the URDF fixed-axis XYZ convention."""
    w, x, y, z = _normalize_quat(tuple(float(v) for v in pose.quaternion))
    r00 = 1.0 - 2.0 * (y * y + z * z)
    r01 = 2.0 * (x * y - w * z)
    r10 = 2.0 * (x * y + w * z)
    r11 = 1.0 - 2.0 * (x * x + z * z)
    r20 = 2.0 * (x * z - w * y)
    r21 = 2.0 * (y * z + w * x)
    r22 = 1.0 - 2.0 * (x * x + y * y)

    if r20 <= -1.0 + 1e-12:
        pitch = math.pi / 2.0
        yaw = 0.0
        roll = math.atan2(r01, r11)
    elif r20 >= 1.0 - 1e-12:
        pitch = -math.pi / 2.0
        yaw = 0.0
        roll = math.atan2(-r01, r11)
    else:
        pitch = math.asin(max(-1.0, min(1.0, -r20)))
        roll = math.atan2(r21, r22)
        yaw = math.atan2(r10, r00)

    xyz = (float(pose.position[0]), float(pose.position[1]), float(pose.position[2]))
    return xyz, (roll, pitch, yaw)


def _format_vec3(values: Sequence[float]) -> str:
    return " ".join(f"{float(v):.8g}" for v in values)


class ArmMountSpec(BaseModel):
    """Declarative specification for mounting one arm URDF onto a shared root link."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    name: str = Field(min_length=1)
    urdf_path: Path | None = None
    prefix: str | None = None
    mount_pose: Pose = Pose(position=(0.0, 0.0, 0.0), quaternion=(1.0, 0.0, 0.0, 0.0))
    joint_limits: dict[str, tuple[FiniteFloat, FiniteFloat]] | None = None
    extra_spheres: dict[str, list[dict[str, Any]]] | None = None
    tcp_link_name: str | None = None
    tcp_parent_link: str | None = None
    tcp_offset: Pose | None = None

    @property
    def effective_prefix(self) -> str:
        return f"{self.name}_" if self.prefix is None else self.prefix

    @model_validator(mode="after")
    def _validate_spec(self):
        _validate_joint_limits_map(self.joint_limits)
        _validate_extra_spheres_map(self.extra_spheres)
        if (self.tcp_link_name is None) != (self.tcp_parent_link is None):
            raise ValueError("tcp_link_name and tcp_parent_link must be specified together")
        return self


@dataclass(frozen=True)
class ComposedUrdfInfo:
    """Summary of a multi-arm URDF assembled by ``compose_multi_arm_urdf``."""

    urdf_path: Path
    root_link: str
    arm_root_links: dict[str, str]
    active_joints_by_arm: dict[str, list[str]]
    links_by_arm: dict[str, list[str]]


def _find_urdf_root_link(root: ET.Element) -> str:
    all_links = [el.attrib["name"] for el in root.findall("link") if "name" in el.attrib]
    child_links = {
        child.attrib["link"]
        for joint in root.findall("joint")
        if (child := joint.find("child")) is not None and "link" in child.attrib
    }
    roots = [link for link in all_links if link not in child_links]
    if len(roots) != 1:
        raise ValueError(f"Expected exactly 1 root link in URDF, found {roots}")
    return roots[0]


def compose_multi_arm_urdf(
    arms: Sequence[ArmMountSpec],
    output_urdf_path: Path,
    *,
    robot_name: str = "composed_multi_arm",
    root_link: str = "world_base_link",
    resolve_mesh_paths: bool = True,
    clamp_to_urdf_limits: bool = True,
    default_velocity: float = 3.14,
) -> ComposedUrdfInfo:
    """Mount 1..N single-arm URDF trees onto ``root_link`` to form one unified URDF."""
    if not arms:
        raise ValueError("compose_multi_arm_urdf requires at least one ArmMountSpec")
    names = [arm.name for arm in arms]
    if len(set(names)) != len(names):
        raise ValueError(f"Duplicate arm names in compose_multi_arm_urdf: {names}")
    prefixes = [arm.effective_prefix for arm in arms]
    if len(arms) > 1 and len(set(prefixes)) != len(prefixes):
        raise ValueError(f"Multi-arm composition requires distinct prefixes per arm, got {prefixes}")

    composed_root = ET.Element("robot", {"name": robot_name})
    ET.SubElement(composed_root, "link", {"name": root_link})

    arm_root_links: dict[str, str] = {}
    active_joints_by_arm: dict[str, list[str]] = {}
    links_by_arm: dict[str, list[str]] = {}

    for arm in arms:
        if arm.urdf_path is None:
            raise ValueError(f"ArmMountSpec {arm.name!r} requires urdf_path for compose_multi_arm_urdf")
        src_path = arm.urdf_path.expanduser().resolve()
        if not src_path.is_file():
            raise FileNotFoundError(f"Source URDF for arm {arm.name!r} not found: {src_path}")
        src_dir = src_path.parent
        src_tree = ET.parse(src_path)
        src_root = copy.deepcopy(src_tree.getroot())
        orig_root_link = _find_urdf_root_link(src_root)
        pfx = arm.effective_prefix

        prefixed_links: list[str] = []
        for link in src_root.findall("link"):
            orig_name = link.attrib["name"]
            new_name = f"{pfx}{orig_name}"
            link.set("name", new_name)
            prefixed_links.append(new_name)
            for mat in link.findall(".//material"):
                if "name" in mat.attrib:
                    mat.set("name", f"{pfx}{mat.attrib['name']}")
            if resolve_mesh_paths:
                for mesh in link.findall(".//mesh"):
                    filename = mesh.attrib.get("filename", "")
                    if filename and "://" not in filename and not Path(filename).is_absolute():
                        mesh.set("filename", str((src_dir / filename).resolve()))
            composed_root.append(link)

        # Normalize optional joint_limits keys (accept either unprefixed 'joint6' or prefixed 'left_joint6').
        limit_overrides: dict[str, tuple[float, float]] = {}
        if arm.joint_limits:
            for raw_key, bounds in arm.joint_limits.items():
                unprefixed = raw_key.removeprefix(pfx) if pfx and raw_key.startswith(pfx) else raw_key
                limit_overrides[unprefixed] = (float(bounds[0]), float(bounds[1]))

        seen_override_keys: set[str] = set()
        prefixed_active_joints: list[str] = []

        xyz, rpy = pose_to_urdf_origin(arm.mount_pose)
        mount_joint = ET.SubElement(
            composed_root,
            "joint",
            {"name": f"{pfx}mount_joint" if pfx else f"{arm.name}_mount_joint", "type": "fixed"},
        )
        ET.SubElement(mount_joint, "origin", {"xyz": _format_vec3(xyz), "rpy": _format_vec3(rpy)})
        ET.SubElement(mount_joint, "parent", {"link": root_link})
        ET.SubElement(mount_joint, "child", {"link": f"{pfx}{orig_root_link}"})

        for joint in src_root.findall("joint"):
            orig_jname = joint.attrib["name"]
            new_jname = f"{pfx}{orig_jname}"
            joint.set("name", new_jname)
            parent_el = joint.find("parent")
            child_el = joint.find("child")
            if parent_el is not None and "link" in parent_el.attrib:
                parent_el.set("link", f"{pfx}{parent_el.attrib['link']}")
            if child_el is not None and "link" in child_el.attrib:
                child_el.set("link", f"{pfx}{child_el.attrib['link']}")
            mimic_el = joint.find("mimic")
            if mimic_el is not None and "joint" in mimic_el.attrib:
                mimic_el.set("joint", f"{pfx}{mimic_el.attrib['joint']}")

            jtype = joint.attrib.get("type", "fixed")
            if jtype != "fixed":
                if mimic_el is None:
                    prefixed_active_joints.append(new_jname)
                limit_el = joint.find("limit")
                if limit_el is not None and float(limit_el.attrib.get("velocity", "0") or 0.0) <= 0.0:
                    limit_el.set("velocity", f"{default_velocity:g}")
                if orig_jname in limit_overrides:
                    seen_override_keys.add(orig_jname)
                    lo_f, hi_f = limit_overrides[orig_jname]
                    if limit_el is None:
                        limit_el = ET.SubElement(joint, "limit", {"effort": "100", "velocity": f"{default_velocity:g}"})
                    if jtype == "continuous" or not clamp_to_urdf_limits:
                        if jtype == "continuous":
                            joint.set("type", "revolute")
                        eff_lo, eff_hi = lo_f, hi_f
                    else:
                        u_lo = float(limit_el.attrib["lower"]) if "lower" in limit_el.attrib else lo_f
                        u_hi = float(limit_el.attrib["upper"]) if "upper" in limit_el.attrib else hi_f
                        eff_lo, eff_hi = max(u_lo, lo_f), min(u_hi, hi_f)
                        if eff_lo >= eff_hi:
                            raise ValueError(
                                f"Arm {arm.name!r} joint_limits override [{lo_f}, {hi_f}] for {orig_jname!r} "
                                f"has empty intersection with URDF limits [{u_lo}, {u_hi}]"
                            )
                    limit_el.set("lower", f"{eff_lo:.8g}")
                    limit_el.set("upper", f"{eff_hi:.8g}")

            composed_root.append(joint)

        unknown_overrides = set(limit_overrides) - seen_override_keys
        if unknown_overrides:
            raise ValueError(
                f"Arm {arm.name!r} joint_limits referenced unknown or fixed URDF joints: {sorted(unknown_overrides)}"
            )

        if arm.tcp_link_name is not None and arm.tcp_parent_link is not None:
            parent_name = (
                arm.tcp_parent_link
                if arm.tcp_parent_link in prefixed_links
                else f"{pfx}{arm.tcp_parent_link}"
            )
            if parent_name not in prefixed_links:
                raise ValueError(f"Arm {arm.name!r} tcp_parent_link {arm.tcp_parent_link!r} not found in URDF")
            tcp_name = arm.tcp_link_name if arm.tcp_link_name.startswith(pfx) else f"{pfx}{arm.tcp_link_name}"
            ET.SubElement(composed_root, "link", {"name": tcp_name})
            prefixed_links.append(tcp_name)
            tcp_pose = arm.tcp_offset or Pose(position=(0.0, 0.0, 0.0), quaternion=(1.0, 0.0, 0.0, 0.0))
            t_xyz, t_rpy = pose_to_urdf_origin(tcp_pose)
            tcp_joint = ET.SubElement(
                composed_root,
                "joint",
                {"name": f"{tcp_name}_fixed_joint", "type": "fixed"},
            )
            ET.SubElement(tcp_joint, "origin", {"xyz": _format_vec3(t_xyz), "rpy": _format_vec3(t_rpy)})
            ET.SubElement(tcp_joint, "parent", {"link": parent_name})
            ET.SubElement(tcp_joint, "child", {"link": tcp_name})

        arm_root_links[arm.name] = f"{pfx}{orig_root_link}"
        active_joints_by_arm[arm.name] = prefixed_active_joints
        links_by_arm[arm.name] = prefixed_links

    out_path = Path(output_urdf_path).expanduser()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    tree = ET.ElementTree(composed_root)
    ET.indent(tree, space="  ")
    tree.write(out_path, encoding="utf-8", xml_declaration=True)
    return ComposedUrdfInfo(
        urdf_path=out_path,
        root_link=root_link,
        arm_root_links=arm_root_links,
        active_joints_by_arm=active_joints_by_arm,
        links_by_arm=links_by_arm,
    )


def compose_multi_arm_curobo_cfg(
    single_arm_cfg: Mapping[str, Any],
    arms: Sequence[ArmMountSpec],
    *,
    urdf_path: str,
    root_link: str = "world_base_link",
    ignore_mounted_bases: bool = True,
) -> dict[str, Any]:
    """Compose a unified multi-``tool_frames`` cuRobo 2.0 ``robot_cfg`` from a single-arm template on CPU.

    Because each mounted arm's link frames preserve their link-local geometry,
    link-local collision spheres, self-collision buffers, intra-arm ignore pairs,
    locked gripper joints, and C-space weights map directly under each arm's prefix,
    while inter-arm link pairs remain active in the unified self-collision matrix.
    """
    if not arms:
        raise ValueError("compose_multi_arm_curobo_cfg requires at least one ArmMountSpec")
    prefixes = [arm.effective_prefix for arm in arms]
    if len(arms) > 1 and len(set(prefixes)) != len(prefixes):
        raise ValueError(f"Multi-arm cuRobo composition requires distinct prefixes, got {prefixes}")

    src_robot = dict(single_arm_cfg.get("robot_cfg", single_arm_cfg))
    src_kin = dict(src_robot.get("kinematics", {}))
    src_base = str(src_kin.get("base_link", "base_link"))
    src_tools = [str(t) for t in (src_kin.get("tool_frames") or ())]
    if len(src_tools) != 1:
        raise ValueError(f"Expected single-arm cuRobo template with 1 tool_frame, got {src_tools}")
    src_ee = src_tools[0]

    src_spheres: Mapping[str, Any] = src_kin.get("collision_spheres") or {}
    src_links = [str(l) for l in (src_kin.get("collision_link_names") or list(src_spheres.keys()))]
    src_buffers: Mapping[str, Any] = src_kin.get("self_collision_buffer") or {}
    src_ignore: Mapping[str, Sequence[str]] = src_kin.get("self_collision_ignore") or {}
    src_locks: Mapping[str, Any] = src_kin.get("lock_joints") or {}
    src_cspace: Mapping[str, Any] = src_kin.get("cspace") or {}
    src_joints = [str(j) for j in (src_cspace.get("joint_names") or ())]
    if not src_joints:
        raise ValueError("Single-arm cuRobo template is missing kinematics.cspace.joint_names")

    tool_frames: list[str] = []
    collision_link_names: list[str] = []
    collision_spheres: dict[str, list[dict[str, Any]]] = {}
    self_collision_buffer: dict[str, float] = {}
    ignored: dict[str, set[str]] = {}
    lock_joints: dict[str, float] = {}
    joint_names: list[str] = []
    mounted_bases: list[str] = []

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
    cspace_lists: dict[str, list[float]] = {}
    for key in per_joint_keys:
        val = src_cspace.get(key)
        if isinstance(val, list) and len(val) == len(src_joints):
            cspace_lists[key] = []

    for arm in arms:
        pfx = arm.effective_prefix
        mounted_bases.append(f"{pfx}{src_base}")
        if arm.tcp_link_name is not None:
            tcp_name = arm.tcp_link_name if arm.tcp_link_name.startswith(pfx) else f"{pfx}{arm.tcp_link_name}"
            tool_frames.append(tcp_name)
        else:
            tool_frames.append(f"{pfx}{src_ee}")

        for link in src_links:
            p_link = f"{pfx}{link}"
            collision_link_names.append(p_link)
            collision_spheres[p_link] = [
                {"center": [float(c) for c in item["center"]], "radius": float(item["radius"])}
                for item in (src_spheres.get(link) or ())
            ]
            self_collision_buffer[p_link] = float(src_buffers.get(link, 0.0))

        for link, peers in src_ignore.items():
            p_link = f"{pfx}{link}"
            for peer in peers:
                p_peer = f"{pfx}{peer}"
                ignored.setdefault(p_link, set()).add(p_peer)
                ignored.setdefault(p_peer, set()).add(p_link)

        for jname, jval in src_locks.items():
            lock_joints[f"{pfx}{jname}"] = float(jval)

        for idx, jname in enumerate(src_joints):
            joint_names.append(f"{pfx}{jname}")
            for key, acc in cspace_lists.items():
                val_float = float(src_cspace[key][idx])
                if key == "default_joint_position" and arm.joint_limits:
                    bounds = arm.joint_limits.get(jname) or arm.joint_limits.get(f"{pfx}{jname}")
                    if bounds is not None:
                        lo, hi = float(bounds[0]), float(bounds[1])
                        val_float = min(max(val_float, lo), hi)
                acc.append(val_float)

    if ignore_mounted_bases and len(mounted_bases) > 1:
        for i, first in enumerate(mounted_bases):
            for second in mounted_bases[i + 1 :]:
                ignored.setdefault(first, set()).add(second)
                ignored.setdefault(second, set()).add(first)

    cspace_out: dict[str, Any] = {"joint_names": joint_names}
    for key, values in cspace_lists.items():
        cspace_out[key] = values
    for scalar_key in ("max_acceleration", "max_jerk", "position_limit_clip"):
        if scalar_key in src_cspace and not isinstance(src_cspace[scalar_key], list):
            cspace_out[scalar_key] = float(src_cspace[scalar_key])
    cspace_out.setdefault("default_joint_position", [0.0] * len(joint_names))
    cspace_out.setdefault("cspace_distance_weight", [1.0] * len(joint_names))
    cspace_out.setdefault("null_space_weight", [1.0] * len(joint_names))
    cspace_out.setdefault("max_acceleration", 4.0)
    cspace_out.setdefault("max_jerk", 40.0)

    kinematics_out: dict[str, Any] = {
        "format_version": 2.0,
        "urdf_path": urdf_path,
        "base_link": root_link,
        "tool_frames": tool_frames,
        **({"lock_joints": lock_joints} if lock_joints else {}),
        "collision_link_names": collision_link_names,
        "collision_spheres": collision_spheres,
        "collision_sphere_buffer": float(src_kin.get("collision_sphere_buffer", 0.0)),
        "self_collision_buffer": self_collision_buffer,
        "self_collision_ignore": {
            link: sorted(ignored[link]) for link in collision_link_names if ignored.get(link)
        },
        "cspace": cspace_out,
    }

    for arm in arms:
        if arm.extra_spheres:
            pfx = arm.effective_prefix
            prefixed_extra = {
                (link if link.startswith(pfx) else f"{pfx}{link}"): spheres
                for link, spheres in arm.extra_spheres.items()
            }
            _merge_extra_spheres(kinematics_out, prefixed_extra)

    return {
        "robot_cfg": {
            "kinematics": kinematics_out,
            "load_dynamics": False,
        }
    }


def _import_headless_robot_builder() -> Any:
    """Import ``curobo.robot_builder.RobotBuilder`` safely on headless servers without ``viser``."""
    try:
        import curobo._src.util.viser_visualizer  # noqa: F401
    except ImportError:
        stub = types.ModuleType("curobo._src.util.viser_visualizer")

        class _ViserVisualizerStub:
            def __init__(self, *args: Any, **kwargs: Any) -> None:
                raise RuntimeError("Viser GUI visualization is unavailable on headless hosts")

        stub.ViserVisualizer = _ViserVisualizerStub  # type: ignore[attr-defined]
        sys.modules["curobo._src.util.viser_visualizer"] = stub
    from curobo.robot_builder import RobotBuilder

    return RobotBuilder


def build_curobo_robot_yaml(
    urdf_path: Path,
    output_yaml_path: Path,
    *,
    tool_frames: Sequence[str],
    asset_path: Path | None = None,
    base_link: str | None = None,
    recorded_urdf_path: str | None = None,
    sphere_density: float = 1.0,
    surface_radius: float = 0.002,
    use_collision_mesh: bool = False,
    collision_matrix_samples: int = 1000,
    custom_ignore: Mapping[str, list[str]] | None = None,
    joint_limits: Mapping[str, tuple[float, float]] | None = None,
    lock_joints: Mapping[str, float] | None = None,
    cspace_joint_names: Sequence[str] | None = None,
    extra_spheres: Mapping[str, Sequence[Mapping[str, Any]]] | None = None,
    device: str = "cuda:0",
) -> Path:
    """Auto-fit collision spheres and self-collision exemptions via cuRobo 2.0 ``RobotBuilder``."""
    if not tool_frames:
        raise ValueError("build_curobo_robot_yaml requires at least one tool_frame")
    resolved_urdf = Path(urdf_path).expanduser().resolve()
    if not resolved_urdf.is_file():
        raise FileNotFoundError(f"URDF file not found: {resolved_urdf}")
    resolved_assets = (resolved_urdf.parent if asset_path is None else Path(asset_path).expanduser().resolve())

    try:
        import torch
        from curobo.types import DeviceCfg

        RobotBuilder = _import_headless_robot_builder()
    except ImportError as error:
        raise RuntimeError(
            "Automatic mesh sphere fitting requires NVIDIA CUDA, PyTorch, and cuRobo 2.0; "
            "or pass --single-arm-yaml to compose a multi-arm YAML offline on CPU"
        ) from error

    patched_urdf, temp_urdf = _sanitize_urdf_for_curobo(
        resolved_urdf,
        joint_limits=joint_limits,
    )
    out_path = Path(output_yaml_path).expanduser()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    try:
        device_cfg = DeviceCfg(device=torch.device(device), dtype=torch.float32)
        builder = RobotBuilder(
            str(patched_urdf),
            asset_path=str(resolved_assets),
            tool_frames=list(tool_frames),
            device_cfg=device_cfg,
        )
        builder.fit_collision_spheres(
            sphere_density=float(sphere_density),
            surface_radius=float(surface_radius),
            use_collision_mesh=bool(use_collision_mesh),
        )
        builder.compute_collision_matrix(
            num_samples=int(collision_matrix_samples),
            custom_ignore=dict(custom_ignore) if custom_ignore else None,
        )
        built = builder.build()
        builder.save(built, str(out_path), include_cspace=True)

        loaded = yaml.safe_load(out_path.read_text(encoding="utf-8"))
        robot_cfg = dict(loaded.get("robot_cfg", loaded))
        kin = dict(robot_cfg.get("kinematics", {}))
        kin["urdf_path"] = recorded_urdf_path if recorded_urdf_path is not None else str(resolved_urdf)
        if base_link is not None:
            kin["base_link"] = base_link
        kin["tool_frames"] = list(tool_frames)
        if lock_joints:
            merged_locks = dict(kin.get("lock_joints") or {})
            merged_locks.update({k: float(v) for k, v in lock_joints.items()})
            kin["lock_joints"] = merged_locks
        if cspace_joint_names is not None:
            bounds = _read_urdf_joint_bounds(patched_urdf)
            kin["cspace"] = _remap_cspace_for_joints(kin.get("cspace"), list(cspace_joint_names), bounds)
        if extra_spheres:
            _merge_extra_spheres(kin, extra_spheres)
        normalized = {"robot_cfg": {**robot_cfg, "kinematics": kin}}
        out_path.write_text(
            yaml.safe_dump(normalized, sort_keys=False, default_flow_style=None),
            encoding="utf-8",
        )
    finally:
        if temp_urdf is not None:
            temp_urdf.unlink(missing_ok=True)
    return out_path

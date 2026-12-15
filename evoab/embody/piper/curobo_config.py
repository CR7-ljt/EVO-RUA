"""cuRobo 2.0 single-arm and unified dual-arm configuration templates for AgileX Piper.

Demonstrates EvoAB's zero-boilerplate embodiment integration on top of the
unified multi-``tool_frames`` ``CuRoboMotionPlanner`` and ``curobo_builder``:
no hand-written ``kinematics.py`` or ``self_collision.py`` is needed. Link
capsule envelopes follow the public ``agilexrobotics/Piper_ros``
(``piper_description``) 6-DoF + parallel-jaw URDF kinematic chain, with the
grasp site at ``+0.135 m`` along ``link6`` ``+Z``.
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import math
from pathlib import Path
from typing import Any, Literal

import yaml

from evoab.embody.runtime import (
    ArmMountSpec,
    CuboidObstacle,
    CuRoboArmConfig,
    CuRoboConfig,
    capsule_to_spheres,
    compose_multi_arm_curobo_cfg,
)
from evoab.envs.protocol.contracts import Pose

PIPER_JOINT_NAMES: tuple[str, ...] = (
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5",
    "joint6",
)
PIPER_DEFAULT_JOINTS: tuple[float, ...] = (0.0, 0.0, 0.0, 0.628319, 0.0, 0.0)
PIPER_LOCK_JOINTS: dict[str, float] = {"joint7": 0.05, "joint8": 0.05}
PIPER_GRASP_OFFSET_Z: float = 0.135

# Standard cable-safe joint limits in radians (protects wrist camera USB + external 4-wire gripper harness,
# while permitting physical resting-cradle stop tolerances J2 >= -3 deg and J3 <= +5 deg).
PIPER_CABLE_JOINT_LIMITS_RAD: dict[str, tuple[float, float]] = {
    "joint1": (math.radians(-140.0), math.radians(140.0)),
    "joint2": (math.radians(-3.0), math.radians(170.0)),
    "joint3": (math.radians(-160.0), math.radians(5.0)),
    "joint4": (math.radians(-85.0), math.radians(85.0)),
    "joint5": (math.radians(-68.0), math.radians(68.0)),
    "joint6": (math.radians(-85.0), math.radians(85.0)),
}

# Link-local capsules (link_name, start_xyz, end_xyz, radius_m) fitted to Piper_ros CAD link meshes
# (preserving the sculpted shoulder cradle pocket so folded resting poses J2~0, J3~0, J4~36 deg are collision-free).
_PIPER_LINK_CAPSULES: tuple[
    tuple[str, tuple[float, float, float], tuple[float, float, float], float],
    ...,
] = (
    ("base_link", (-0.008, 0.0, 0.042), (-0.008, 0.0, 0.052), 0.038),
    ("link1", (0.0, 0.0, -0.009), (0.0, 0.0, 0.001), 0.034),
    ("link2", (0.030, -0.008, 0.0), (0.275, -0.015, 0.0), 0.042),
    ("link3", (0.0, -0.002, 0.0), (0.268, -0.002, 0.0), 0.035),
    ("link4", (0.005, -0.005, 0.0), (0.076, -0.052, 0.0), 0.032),
    ("link5", (0.0, -0.006, -0.008), (0.0, -0.006, 0.004), 0.025),
    ("link6", (0.0, 0.0, -0.006), (0.0, 0.0, -0.006), 0.021),
    ("gripper_base", (-0.004, -0.045, 0.033), (-0.004, 0.045, 0.033), 0.030),
    ("link7", (0.0, -0.064, 0.013), (0.0, -0.012, 0.013), 0.015),
    ("link8", (0.0, -0.064, 0.013), (0.0, -0.012, 0.013), 0.015),
)

_PIPER_IGNORE_PAIRS: tuple[tuple[str, str], ...] = (
    ("base_link", "link1"),
    ("base_link", "link2"),
    ("link1", "link2"),
    ("link1", "link3"),
    ("link2", "link3"),
    ("link2", "link4"),
    ("link3", "link4"),
    ("link3", "link5"),
    ("link4", "link5"),
    ("link4", "link6"),
    ("link5", "link6"),
    ("link5", "gripper_base"),
    ("link6", "gripper_base"),
    ("link6", "link7"),
    ("link6", "link8"),
    ("gripper_base", "link7"),
    ("gripper_base", "link8"),
    ("link7", "link8"),
)

_CUROBO_DIR = Path(__file__).resolve().parent / "curobo"


def piper_arm_joints(prefix: str = "") -> list[str]:
    """Return Piper's 6 active revolute joint names with an optional multi-arm prefix."""
    return [f"{prefix}{name}" for name in PIPER_JOINT_NAMES]


def piper_cable_joint_limits(prefix: str = "") -> dict[str, tuple[float, float]]:
    """Return Piper's cable-safe joint limits keyed with ``prefix`` (e.g. ``'left_'``)."""
    return {
        f"{prefix}{name}": (round(lo, 6), round(hi, 6))
        for name, (lo, hi) in PIPER_CABLE_JOINT_LIMITS_RAD.items()
    }


def piper_wrist_camera_spheres(
    *,
    offset_xyz: tuple[float, float, float] = (-0.055, 0.0, 0.035),
    half_width_y: float = 0.032,
    radius_m: float = 0.026,
) -> list[dict[str, Any]]:
    """Build protective spheres in ``link6`` coordinates for an optional wrist RGB-D camera."""
    cx, cy, cz = offset_xyz
    return capsule_to_spheres(
        (cx, cy - half_width_y, cz),
        (cx, cy + half_width_y, cz),
        radius_m,
    )


def piper_curobo_template_path(mode: Literal["single", "dual"] = "dual") -> Path:
    """Return the packaged cuRobo 2.0 YAML template path for single-arm or unified dual-arm Piper."""
    if mode == "single":
        return _CUROBO_DIR / "piper_single.yml"
    if mode == "dual":
        return _CUROBO_DIR / "piper_dual.yml"
    raise ValueError(f"Piper template mode must be 'single' or 'dual', got {mode!r}")


def piper_collision_spheres(*, max_spacing_ratio: float = 0.65) -> dict[str, list[dict[str, Any]]]:
    """Build per-link cuRobo collision spheres for one AgileX Piper arm + parallel gripper."""
    return {
        link: capsule_to_spheres(start, end, radius, max_spacing_ratio=max_spacing_ratio)
        for link, start, end, radius in _PIPER_LINK_CAPSULES
    }


def piper_self_collision_ignore() -> dict[str, list[str]]:
    """Build symmetric cuRobo self-collision ignore map for one AgileX Piper arm."""
    link_names = [link for link, *_ in _PIPER_LINK_CAPSULES]
    ignored: dict[str, set[str]] = {link: set() for link in link_names}
    for first, second in _PIPER_IGNORE_PAIRS:
        ignored[first].add(second)
        ignored[second].add(first)
    return {link: sorted(ignored[link]) for link in link_names if ignored[link]}


def build_piper_single_curobo_robot_cfg(
    *,
    urdf_path: str = "piper.urdf",
    base_link: str = "base_link",
    ee_link: str = "link6",
    max_spacing_ratio: float = 0.65,
    max_acceleration: float = 6.0,
    max_jerk: float = 80.0,
) -> dict[str, Any]:
    """Build a cuRobo 2.0 robot configuration dictionary for a single AgileX Piper arm."""
    link_names = [link for link, *_ in _PIPER_LINK_CAPSULES]
    spheres = piper_collision_spheres(max_spacing_ratio=max_spacing_ratio)
    joints = list(PIPER_JOINT_NAMES)
    return {
        "robot_cfg": {
            "kinematics": {
                "format_version": 2.0,
                "urdf_path": urdf_path,
                "base_link": base_link,
                "tool_frames": [ee_link],
                "lock_joints": dict(PIPER_LOCK_JOINTS),
                "collision_link_names": link_names,
                "collision_spheres": spheres,
                "collision_sphere_buffer": 0.0,
                "self_collision_buffer": {link: 0.0 for link in link_names},
                "self_collision_ignore": piper_self_collision_ignore(),
                "cspace": {
                    "joint_names": joints,
                    "default_joint_position": [round(v, 6) for v in PIPER_DEFAULT_JOINTS],
                    "cspace_distance_weight": [1.0] * len(joints),
                    "null_space_weight": [1.0] * len(joints),
                    "max_acceleration": float(max_acceleration),
                    "max_jerk": float(max_jerk),
                },
            },
            "load_dynamics": False,
        }
    }


def build_piper_dual_curobo_robot_cfg(
    *,
    urdf_path: str = "piper_dual.urdf",
    root_link: str = "world_base_link",
    sides: Sequence[str] = ("left", "right"),
    max_spacing_ratio: float = 0.65,
    max_acceleration: float = 6.0,
    max_jerk: float = 80.0,
) -> dict[str, Any]:
    """Compose a unified multi-``tool_frames`` dual-arm Piper cuRobo 2.0 configuration."""
    single_cfg = build_piper_single_curobo_robot_cfg(
        max_spacing_ratio=max_spacing_ratio,
        max_acceleration=max_acceleration,
        max_jerk=max_jerk,
    )
    mount_specs = [ArmMountSpec(name=side) for side in sides]
    return compose_multi_arm_curobo_cfg(
        single_cfg,
        mount_specs,
        urdf_path=urdf_path,
        root_link=root_link,
    )


def build_piper_dual_curobo_config(
    dual_urdf_path: Path,
    *,
    grasp_offset_z: float = PIPER_GRASP_OFFSET_Z,
    cable_safe_limits: bool = True,
    wrist_camera: bool = False,
    table_height_z: float | None = None,
    cuboids: Sequence[CuboidObstacle] = (),
    device: str = "cuda:0",
    warmup: bool = True,
) -> CuRoboConfig:
    """Build a unified 12-DoF dual-arm ``CuRoboConfig`` over ``piper_dual.yml``."""
    offset = (
        Pose(position=(0.0, 0.0, float(grasp_offset_z)), quaternion=(1.0, 0.0, 0.0, 0.0))
        if abs(grasp_offset_z) > 1e-9
        else None
    )
    joint_limits: dict[str, tuple[float, float]] | None = None
    if cable_safe_limits:
        joint_limits = {
            **piper_cable_joint_limits("left_"),
            **piper_cable_joint_limits("right_"),
        }
    extra_spheres: dict[str, list[dict[str, Any]]] | None = None
    if wrist_camera:
        cam_spheres = piper_wrist_camera_spheres()
        extra_spheres = {
            "left_link6": list(cam_spheres),
            "right_link6": list(cam_spheres),
        }
    return CuRoboConfig(
        robot_config_path=piper_curobo_template_path("dual"),
        urdf_path=Path(dual_urdf_path).resolve(),
        base_link="world_base_link",
        joint_limits=joint_limits,
        extra_spheres=extra_spheres,
        arms={
            side: CuRoboArmConfig(
                ee_link=f"{side}_link6",
                joint_names=piper_arm_joints(f"{side}_"),
                tool_pose_offset=offset,
            )
            for side in ("left", "right")
        },
        table_height_z=table_height_z,
        cuboids=list(cuboids),
        device=device,
        warmup=warmup,
    )


def export_piper_curobo_templates(
    output_dir: Path | None = None,
    *,
    single_urdf_path: str = "piper.urdf",
    dual_urdf_path: str = "piper_dual.urdf",
    max_spacing_ratio: float = 0.65,
) -> dict[str, Path]:
    """Write ``piper_single.yml`` and unified ``piper_dual.yml`` cuRobo 2.0 templates."""
    target_dir = _CUROBO_DIR if output_dir is None else Path(output_dir)
    target_dir.mkdir(parents=True, exist_ok=True)
    header = (
        "# Generated from evoab/embody/piper/curobo_config.py link capsule geometry\n"
        "# (agilexrobotics/Piper_ros piper_description kinematic chain; grasp site +0.135 m Z from link6).\n"
        "# Compose dual-arm URDF mounts with `evoab robots build-curobo` or `compose_multi_arm_urdf`.\n"
    )
    single_path = target_dir / "piper_single.yml"
    dual_path = target_dir / "piper_dual.yml"
    single_cfg = build_piper_single_curobo_robot_cfg(
        urdf_path=single_urdf_path,
        max_spacing_ratio=max_spacing_ratio,
    )
    dual_cfg = build_piper_dual_curobo_robot_cfg(
        urdf_path=dual_urdf_path,
        max_spacing_ratio=max_spacing_ratio,
    )
    single_path.write_text(
        header + yaml.safe_dump(single_cfg, sort_keys=False, default_flow_style=None),
        encoding="utf-8",
    )
    dual_path.write_text(
        header + yaml.safe_dump(dual_cfg, sort_keys=False, default_flow_style=None),
        encoding="utf-8",
    )
    return {"single": single_path, "dual": dual_path}


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Export AgileX Piper cuRobo 2.0 YAML templates.")
    parser.add_argument("--output-dir", type=Path, default=_CUROBO_DIR)
    parser.add_argument("--single-urdf-path", default="piper.urdf")
    parser.add_argument("--dual-urdf-path", default="piper_dual.urdf")
    parser.add_argument("--max-spacing-ratio", type=float, default=0.65)
    args = parser.parse_args(argv)
    written = export_piper_curobo_templates(
        args.output_dir,
        single_urdf_path=args.single_urdf_path,
        dual_urdf_path=args.dual_urdf_path,
        max_spacing_ratio=args.max_spacing_ratio,
    )
    for key, path in written.items():
        print(f"{key}: {path}")


if __name__ == "__main__":
    main()

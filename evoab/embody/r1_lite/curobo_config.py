"""Generate cuRobo 2.0 robot and collision-sphere YAML templates from Galaxea R1 Lite capsules.

Uses ``evoab.embody.r1_lite.self_collision`` as the single source of truth for
R1 Lite link capsule geometry (fitted to ``OpenGalaxea/GalaxeaManipSim``
``robot.urdf`` at ``abe7f5161eeaa150e6eaffdf443af5df7f23f356``) so
self-collision spheres and wrist exclusion pairs stay aligned across CPU capsule
checks and GPU cuRobo planning.
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any, Literal

import yaml

from evoab.embody.r1_lite.interface import ARMS, arm_joints
from evoab.embody.r1_lite.self_collision import _PROFILE
from evoab.embody.runtime import CuboidObstacle, CuRoboArmConfig, CuRoboConfig, capsule_to_spheres
from evoab.envs.protocol.contracts import Pose

Side = Literal["left", "right"]

_DEFAULT_JOINTS: dict[Side, list[float]] = {
    "left": [0.0, 1.0, -1.4, 0.0, 0.4, 0.0],
    "right": [0.0, 1.0, -1.4, 0.0, 0.4, 0.0],
}

_STOCK_LOCK_JOINTS: dict[str, float] = {
    "torso_joint1": 0.0,
    "torso_joint2": 0.0,
    "torso_joint3": 0.0,
}

_CUROBO_DIR = Path(__file__).resolve().parent / "curobo"


def r1_lite_curobo_template_path(side: Side) -> Path:
    """Return the packaged cuRobo 2.0 YAML template path for one R1 Lite arm."""
    if side not in ARMS:
        raise ValueError("R1 Lite side must be 'left' or 'right'")
    return _CUROBO_DIR / f"r1_lite_{side}.yml"


def r1_lite_collision_spheres(
    side: Side,
    *,
    max_spacing_ratio: float = 0.65,
) -> dict[str, list[dict[str, Any]]]:
    """Build per-link cuRobo collision spheres for one R1 Lite arm."""
    if side not in ARMS:
        raise ValueError("R1 Lite side must be 'left' or 'right'")
    spheres_by_link: dict[str, list[dict[str, Any]]] = {}
    for suffix, _frame, start, end, radius in _PROFILE:
        spheres_by_link[f"{side}_{suffix}"] = capsule_to_spheres(
            start,
            end,
            radius,
            max_spacing_ratio=max_spacing_ratio,
        )
    return spheres_by_link


def r1_lite_self_collision_ignore(side: Side) -> dict[str, list[str]]:
    """Build symmetric cuRobo self-collision ignore map matching ``make_r1_collision``."""
    if side not in ARMS:
        raise ValueError("R1 Lite side must be 'left' or 'right'")
    link_names = [f"{side}_{suffix}" for suffix, *_ in _PROFILE]
    ignored: dict[str, set[str]] = {link: set() for link in link_names}
    for first, second in zip(link_names, link_names[1:]):
        ignored[first].add(second)
        ignored[second].add(first)
    # link4 and link6 envelopes overlap at the nominal tabletop home posture across link5.
    link4, link6 = f"{side}_arm_link4", f"{side}_arm_link6"
    ignored[link4].add(link6)
    ignored[link6].add(link4)
    return {link: sorted(ignored[link]) for link in link_names if ignored[link]}


def build_r1_lite_curobo_robot_cfg(
    side: Side,
    *,
    urdf_path: str = "robot.urdf",
    base_link: str = "base_link",
    ee_link: str | None = None,
    max_spacing_ratio: float = 0.65,
    max_acceleration: float = 4.0,
    max_jerk: float = 40.0,
) -> dict[str, Any]:
    """Build a complete cuRobo 2.0 robot configuration dictionary for one R1 Lite arm."""
    if side not in ARMS:
        raise ValueError("R1 Lite side must be 'left' or 'right'")
    link_names = [f"{side}_{suffix}" for suffix, *_ in _PROFILE]
    spheres = r1_lite_collision_spheres(side, max_spacing_ratio=max_spacing_ratio)
    joints = arm_joints(side)
    tool_frame = f"{side}_gripper_link" if ee_link is None else ee_link
    return {
        "robot_cfg": {
            "kinematics": {
                "format_version": 2.0,
                "urdf_path": urdf_path,
                "base_link": base_link,
                "tool_frames": [tool_frame],
                "lock_joints": dict(_STOCK_LOCK_JOINTS),
                "collision_link_names": link_names,
                "collision_spheres": spheres,
                "collision_sphere_buffer": 0.0,
                "self_collision_buffer": {link: 0.0 for link in link_names},
                "self_collision_ignore": r1_lite_self_collision_ignore(side),
                "cspace": {
                    "joint_names": joints,
                    "default_joint_position": list(_DEFAULT_JOINTS[side]),
                    "cspace_distance_weight": [1.0] * len(joints),
                    "null_space_weight": [1.0] * len(joints),
                    "max_acceleration": float(max_acceleration),
                    "max_jerk": float(max_jerk),
                },
            },
            "load_dynamics": False,
        }
    }


def build_r1_lite_stock_curobo_config(
    urdf_path: Path,
    *,
    tabletop: bool = True,
    table_height_z: float = 0.79,
    grasp_offset_x: float = 0.0,
    device: str = "cuda:0",
    warmup: bool = True,
) -> CuRoboConfig:
    """Build a ``CuRoboConfig`` for fixed-base R1 Lite episodes from the stock URDF."""
    offset = (
        Pose(position=(float(grasp_offset_x), 0.0, 0.0), quaternion=(1.0, 0.0, 0.0, 0.0))
        if abs(grasp_offset_x) > 1e-9
        else None
    )
    cuboids: list[CuboidObstacle] = []
    if tabletop:
        # Matches the table box in evoab.embody.r1_lite.mujoco_sim (half-size 0.26 x 0.38 x 0.025 at x=0.63, y=0).
        cuboids.append(
            CuboidObstacle(
                name="r1_lite_table",
                dims=(0.52, 0.76, 0.05),
                pose=(0.63, 0.0, float(table_height_z - 0.025), 1.0, 0.0, 0.0, 0.0),
            )
        )
    return CuRoboConfig(
        arms={
            side: CuRoboArmConfig(
                robot_config_path=r1_lite_curobo_template_path(side),
                urdf_path=Path(urdf_path).resolve(),
                tool_pose_offset=offset,
            )
            for side in ("left", "right")
        },
        device=device,
        warmup=warmup,
        cuboids=cuboids,
    )


def export_r1_lite_curobo_templates(
    output_dir: Path | None = None,
    *,
    urdf_path: str = "robot.urdf",
    max_spacing_ratio: float = 0.65,
) -> dict[Side, Path]:
    """Write cuRobo 2.0 YAML templates for both R1 Lite arms."""
    target_dir = _CUROBO_DIR if output_dir is None else Path(output_dir)
    target_dir.mkdir(parents=True, exist_ok=True)
    header = (
        "# Generated from evoab/embody/r1_lite/self_collision.py capsule geometry\n"
        "# (OpenGalaxea/GalaxeaManipSim @ abe7f5161eeaa150e6eaffdf443af5df7f23f356).\n"
        "# Override urdf_path, base_link, or ee_link via [planner.arms.<side>] in hardware TOML.\n"
    )
    written: dict[Side, Path] = {}
    for side in ("left", "right"):
        cfg = build_r1_lite_curobo_robot_cfg(
            side,
            urdf_path=urdf_path,
            max_spacing_ratio=max_spacing_ratio,
        )
        out_path = target_dir / f"r1_lite_{side}.yml"
        body = yaml.safe_dump(cfg, sort_keys=False, default_flow_style=None)
        out_path.write_text(header + body, encoding="utf-8")
        written[side] = out_path
    return written


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Export Galaxea R1 Lite cuRobo 2.0 YAML templates.")
    parser.add_argument("--output-dir", type=Path, default=_CUROBO_DIR)
    parser.add_argument("--urdf-path", default="robot.urdf")
    parser.add_argument("--max-spacing-ratio", type=float, default=0.65)
    args = parser.parse_args(argv)
    written = export_r1_lite_curobo_templates(
        args.output_dir,
        urdf_path=args.urdf_path,
        max_spacing_ratio=args.max_spacing_ratio,
    )
    for side, path in written.items():
        print(f"{side}: {path}")


if __name__ == "__main__":
    main()

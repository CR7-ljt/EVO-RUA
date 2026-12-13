"""Generate cuRobo 2.0 robot and collision-sphere YAML templates for Zerith H1 Pro.

Derives collision spheres directly from the analytical proxy geometry in
``evoab.embody.zerith_h1.model`` (pinned to
``PhyAgentOS/adapter-robot-zerith-h1-pro`` at
``caa04ebd32a4cfb8460a1426bf34d6ce08e8a78a``). Each 7-DoF arm is rooted at
``body_yaw_link`` so mobile chassis motion (``BaseCommand``) and 3-DoF torso
articulation (``TorsoCommand``) compose cleanly via ``CuRoboMotionPlanner``'s
dynamic ``base_pose`` and ``update_world`` transforms.
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any, Literal

import yaml

from evoab.embody.runtime import CuRoboArmConfig, CuRoboConfig, box_to_spheres, capsule_to_spheres
from evoab.embody.zerith_h1.model import ARM_AXES, GRASP_X, SIDES
from evoab.envs.protocol.contracts import Pose

Side = Literal["left", "right"]

_DEFAULT_JOINTS: dict[Side, list[float]] = {
    "left": [-0.35, 0.18, 0.0, -0.6, 0.0, 0.0, 0.95],
    "right": [-0.35, -0.18, 0.0, -0.6, 0.0, 0.0, 0.95],
}

# Link-local capsules (start_xyz, end_xyz, radius_m) matching zerith_h1/model.py proxies.
_ARM_CAPSULES: tuple[tuple[str, tuple[float, float, float], tuple[float, float, float], float], ...] = (
    ("shoulder_roll_link", (0.0, 0.0, -0.02), (0.0, 0.0, -0.09), 0.043),
    ("shoulder_yaw_link", (0.0, 0.0, 0.0), (0.04, 0.0, -0.16), 0.040),
    ("elbow_link", (0.005, 0.0, 0.0), (0.064, 0.0, -0.036), 0.035),
    ("wrist_roll_link", (0.018, 0.0, 0.0), (0.153, 0.0, 0.0), 0.035),
)

_CHEST_BOX = ((0.0, 0.0, 0.108), (0.085, 0.105, 0.143))
# Head sphere at nominal zero neck joints in body_yaw_link coordinates (0.2491 + 0.11 + 0.03).
_HEAD_SPHERE = {"center": [0.0, 0.0, 0.3891], "radius": 0.088}
_PALM_BOX = ((0.067, 0.0, 0.012), (0.050, 0.063, 0.030))

_CUROBO_DIR = Path(__file__).resolve().parent / "curobo"


def zerith_h1_arm_joints(side: Side) -> list[str]:
    if side not in SIDES:
        raise ValueError("Zerith H1 side must be 'left' or 'right'")
    return [f"{side}_{axis}_joint" for axis in ARM_AXES]


def zerith_h1_curobo_template_path(side: Side) -> Path:
    """Return the packaged cuRobo 2.0 YAML template path for one Zerith H1 Pro arm."""
    if side not in SIDES:
        raise ValueError("Zerith H1 side must be 'left' or 'right'")
    return _CUROBO_DIR / f"zerith_h1_{side}.yml"


def zerith_h1_collision_spheres(
    side: Side,
    *,
    max_spacing_ratio: float = 0.65,
) -> dict[str, list[dict[str, Any]]]:
    """Build per-link cuRobo collision spheres for one Zerith H1 Pro arm + upper torso."""
    if side not in SIDES:
        raise ValueError("Zerith H1 side must be 'left' or 'right'")
    prefix = f"{side}_"
    spheres_by_link: dict[str, list[dict[str, Any]]] = {
        "body_yaw_link": [
            *box_to_spheres(_CHEST_BOX[0], _CHEST_BOX[1]),
            dict(_HEAD_SPHERE),
        ],
    }
    for suffix, start, end, radius in _ARM_CAPSULES:
        spheres_by_link[prefix + suffix] = capsule_to_spheres(
            start,
            end,
            radius,
            max_spacing_ratio=max_spacing_ratio,
        )
    spheres_by_link[f"{prefix}wrist_pitch_link"] = box_to_spheres(_PALM_BOX[0], _PALM_BOX[1])
    return spheres_by_link


def zerith_h1_self_collision_ignore(side: Side) -> dict[str, list[str]]:
    """Build symmetric cuRobo self-collision ignore map matching ``zerith_h1/model.py`` exclusions."""
    if side not in SIDES:
        raise ValueError("Zerith H1 side must be 'left' or 'right'")
    prefix = f"{side}_"
    collision_links = [
        "body_yaw_link",
        f"{prefix}shoulder_roll_link",
        f"{prefix}shoulder_yaw_link",
        f"{prefix}elbow_link",
        f"{prefix}wrist_roll_link",
        f"{prefix}wrist_pitch_link",
    ]
    ignored: dict[str, set[str]] = {link: set() for link in collision_links}
    # Consecutive collision links (including pairs separated by zero-length pitch/yaw joints).
    for first, second in zip(collision_links, collision_links[1:]):
        ignored[first].add(second)
        ignored[second].add(first)
    # Close-neighbour articulated housings whose outer capsule envelopes touch across one joint.
    extra_pairs = (
        (f"{prefix}shoulder_roll_link", f"{prefix}elbow_link"),
        (f"{prefix}shoulder_yaw_link", f"{prefix}wrist_roll_link"),
    )
    for first, second in extra_pairs:
        ignored[first].add(second)
        ignored[second].add(first)
    return {link: sorted(ignored[link]) for link in collision_links if ignored[link]}


def build_zerith_h1_curobo_robot_cfg(
    side: Side,
    *,
    urdf_path: str = "Zerith_H1_PRO.urdf",
    max_spacing_ratio: float = 0.65,
    max_acceleration: float = 4.0,
    max_jerk: float = 40.0,
) -> dict[str, Any]:
    """Build a complete cuRobo 2.0 robot configuration dictionary for one Zerith H1 Pro arm."""
    if side not in SIDES:
        raise ValueError("Zerith H1 side must be 'left' or 'right'")
    spheres = zerith_h1_collision_spheres(side, max_spacing_ratio=max_spacing_ratio)
    link_names = list(spheres.keys())
    joints = zerith_h1_arm_joints(side)
    return {
        "robot_cfg": {
            "kinematics": {
                "format_version": 2.0,
                "urdf_path": urdf_path,
                "base_link": "body_yaw_link",
                "tool_frames": [f"{side}_wrist_pitch_link"],
                "collision_link_names": link_names,
                "collision_spheres": spheres,
                "collision_sphere_buffer": 0.0,
                "self_collision_buffer": {link: 0.0 for link in link_names},
                "self_collision_ignore": zerith_h1_self_collision_ignore(side),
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


def build_zerith_h1_curobo_config(
    urdf_path: Path,
    *,
    grasp_offset_x: float = GRASP_X,
    device: str = "cuda:0",
    warmup: bool = True,
) -> CuRoboConfig:
    """Build a ``CuRoboConfig`` for Zerith H1 Pro with fingertip ``grasp`` site offsets."""
    offset = Pose(position=(float(grasp_offset_x), 0.0, 0.0), quaternion=(1.0, 0.0, 0.0, 0.0))
    return CuRoboConfig(
        arms={
            side: CuRoboArmConfig(
                robot_config_path=zerith_h1_curobo_template_path(side),
                urdf_path=Path(urdf_path).resolve(),
                tool_pose_offset=offset,
            )
            for side in ("left", "right")
        },
        device=device,
        warmup=warmup,
        max_world_cuboids=24,
    )


def export_zerith_h1_curobo_templates(
    output_dir: Path | None = None,
    *,
    urdf_path: str = "Zerith_H1_PRO.urdf",
    max_spacing_ratio: float = 0.65,
) -> dict[Side, Path]:
    """Write cuRobo 2.0 YAML templates for both Zerith H1 Pro arms."""
    target_dir = _CUROBO_DIR if output_dir is None else Path(output_dir)
    target_dir.mkdir(parents=True, exist_ok=True)
    header = (
        "# Generated from evoab/embody/zerith_h1/model.py collision proxy geometry\n"
        "# (PhyAgentOS/adapter-robot-zerith-h1-pro @ caa04ebd32a4cfb8460a1426bf34d6ce08e8a78a).\n"
        "# Arms plan in body_yaw_link coordinates with fingertip grasp offset (+0.181 m X).\n"
    )
    written: dict[Side, Path] = {}
    for side in ("left", "right"):
        cfg = build_zerith_h1_curobo_robot_cfg(
            side,
            urdf_path=urdf_path,
            max_spacing_ratio=max_spacing_ratio,
        )
        out_path = target_dir / f"zerith_h1_{side}.yml"
        body = yaml.safe_dump(cfg, sort_keys=False, default_flow_style=None)
        out_path.write_text(header + body, encoding="utf-8")
        written[side] = out_path
    return written


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Export Zerith H1 Pro cuRobo 2.0 YAML templates.")
    parser.add_argument("--output-dir", type=Path, default=_CUROBO_DIR)
    parser.add_argument("--urdf-path", default="Zerith_H1_PRO.urdf")
    parser.add_argument("--max-spacing-ratio", type=float, default=0.65)
    args = parser.parse_args(argv)
    written = export_zerith_h1_curobo_templates(
        args.output_dir,
        urdf_path=args.urdf_path,
        max_spacing_ratio=args.max_spacing_ratio,
    )
    for side, path in written.items():
        print(f"{side}: {path}")


if __name__ == "__main__":
    main()

"""Read-only robot discovery, episode inspection, and cuRobo 2.0 YAML configuration building."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import yaml

from evoab.embody import ROBOT_BACKENDS, robot_backend
from evoab.envs import probe_episode


def _load_compose_specs(spec_path: Path):
    from evoab.embody.runtime.curobo_builder import ArmMountSpec, pose_from_matrix

    raw = json.loads(spec_path.read_text(encoding="utf-8"))
    entries = raw["arms"] if isinstance(raw, dict) and "arms" in raw else raw
    if not isinstance(entries, list) or not entries:
        raise ValueError("Compose spec JSON must be a non-empty list of arm objects or {'arms': [...]}")
    specs: list[ArmMountSpec] = []
    base_dir = spec_path.resolve().parent
    for entry in entries:
        item = dict(entry)
        if "mount_matrix" in item:
            item["mount_pose"] = pose_from_matrix(item.pop("mount_matrix"))
        if item.get("urdf_path") is not None:
            upath = Path(str(item["urdf_path"])).expanduser()
            item["urdf_path"] = upath if upath.is_absolute() else (base_dir / upath).resolve()
        specs.append(ArmMountSpec.model_validate(item))
    root_link = raw.get("root_link", "world_base_link") if isinstance(raw, dict) else "world_base_link"
    robot_name = raw.get("robot_name", "composed_multi_arm") if isinstance(raw, dict) else "composed_multi_arm"
    return specs, str(root_link), str(robot_name)


def _run_build_curobo(args: argparse.Namespace) -> dict[str, Any]:
    from evoab.embody.runtime.curobo_builder import (
        build_curobo_robot_yaml,
        compose_multi_arm_curobo_cfg,
        compose_multi_arm_urdf,
    )

    urdf_path: Path | None = args.urdf
    composed_info = None
    specs = None
    root_link = args.base_link or "world_base_link"

    if args.compose_spec is not None:
        specs, spec_root, robot_name = _load_compose_specs(args.compose_spec)
        root_link = args.base_link or spec_root
        if args.output_urdf is not None:
            composed_info = compose_multi_arm_urdf(
                specs,
                args.output_urdf,
                robot_name=robot_name,
                root_link=root_link,
                resolve_mesh_paths=not args.keep_relative_meshes,
            )
            urdf_path = composed_info.urdf_path

        if args.single_arm_yaml is not None:
            single_cfg = yaml.safe_load(args.single_arm_yaml.read_text(encoding="utf-8"))
            recorded_urdf = (
                args.recorded_urdf_path
                or (str(urdf_path) if urdf_path is not None else "composed_multi_arm.urdf")
            )
            multi_cfg = compose_multi_arm_curobo_cfg(
                single_cfg,
                specs,
                urdf_path=recorded_urdf,
                root_link=root_link,
            )
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(
                yaml.safe_dump(multi_cfg, sort_keys=False, default_flow_style=None),
                encoding="utf-8",
            )
            kin = multi_cfg["robot_cfg"]["kinematics"]
            return {
                "mode": "compose_from_single_arm_yaml",
                "output_yaml": str(args.output),
                "output_urdf": str(urdf_path) if urdf_path is not None else None,
                "base_link": kin["base_link"],
                "tool_frames": kin["tool_frames"],
                "joint_count": len(kin["cspace"]["joint_names"]),
                "collision_links": len(kin["collision_link_names"]),
            }

    if urdf_path is None:
        raise ValueError("Provide --urdf PATH, or --compose-spec JSON with --output-urdf PATH")
    tool_frames = list(args.tool_frames or ())
    if not tool_frames:
        raise ValueError("--tool-frames is required when fitting spheres with RobotBuilder")

    out_yaml = build_curobo_robot_yaml(
        urdf_path,
        args.output,
        tool_frames=tool_frames,
        asset_path=args.asset_path,
        base_link=args.base_link,
        recorded_urdf_path=args.recorded_urdf_path,
        sphere_density=args.sphere_density,
        surface_radius=args.surface_radius,
        use_collision_mesh=args.use_collision_mesh,
        collision_matrix_samples=args.collision_samples,
        device=args.device,
    )
    return {
        "mode": "robot_builder_fit",
        "output_yaml": str(out_yaml),
        "urdf": str(urdf_path),
        "tool_frames": tool_frames,
    }


def main(argv):
    parser = argparse.ArgumentParser(prog="evoab robots")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("list", help="Show robots and available backends")
    probe = commands.add_parser("probe", help="Read a prepared service's identity")
    for name in ("robot", "backend", "env-url"):
        probe.add_argument(f"--{name}", required=True)

    builder = commands.add_parser(
        "build-curobo",
        help="Compose multi-arm URDFs and generate cuRobo 2.0 robot YAML configurations",
    )
    builder.add_argument("--urdf", type=Path, help="Input single-tree or pre-composed URDF path")
    builder.add_argument("--compose-spec", type=Path, help="JSON mount specification for multi-arm URDF/YAML composition")
    builder.add_argument("--single-arm-yaml", type=Path, help="Existing single-arm cuRobo 2.0 YAML for CPU multi-arm composition")
    builder.add_argument("--output-urdf", type=Path, help="Output path for composed multi-arm URDF")
    builder.add_argument("--output", type=Path, required=True, help="Output cuRobo 2.0 YAML path")
    builder.add_argument("--tool-frames", nargs="+", help="One or more end-effector link names (e.g. left_link6 right_link6)")
    builder.add_argument("--base-link", help="Optional root base_link override")
    builder.add_argument("--asset-path", type=Path, help="Mesh asset root directory for RobotBuilder")
    builder.add_argument("--recorded-urdf-path", help="urdf_path string written into the generated YAML")
    builder.add_argument("--sphere-density", type=float, default=1.0)
    builder.add_argument("--surface-radius", type=float, default=0.002)
    builder.add_argument("--use-collision-mesh", action="store_true")
    builder.add_argument("--collision-samples", type=int, default=1000)
    builder.add_argument("--keep-relative-meshes", action="store_true")
    builder.add_argument("--device", default="cuda:0")

    args = parser.parse_args(argv)
    if args.command == "list":
        for target in ROBOT_BACKENDS.values():
            print(target.robot, target.backend)
        return
    try:
        if args.command == "build-curobo":
            summary = _run_build_curobo(args)
            print(json.dumps(summary, indent=2))
            return
        target = robot_backend(args.robot, args.backend)
        result = probe_episode(target.integration, args.env_url)
        print(json.dumps({"robot": target.robot, "backend": target.backend, **result}, indent=2))
    except (ValueError, RuntimeError, OSError) as error:
        parser.exit(1, f"{error}\n")

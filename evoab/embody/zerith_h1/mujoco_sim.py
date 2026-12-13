"""Serve a Zerith H1 Pro mobile manipulation episode in MuJoCo."""

from pathlib import Path
import tomllib

from evoab.embody.runtime import CuRoboConfig, CuRoboMotionPlanner
from evoab.envs.protocol.contracts import BASE_MOTION, GRIPPER_PATH_CHECK, TORSO_MOTION
from evoab.envs.simulation import serve_episode, server_parser, source_root

from . import MUJOCO


def main():
    from .adapter import TASK, ZerithH1
    from .curobo_config import build_zerith_h1_curobo_config
    from .model import REVISION

    parser = server_parser(__doc__, 18792, loopback_only=True)
    parser.add_argument("--max-steps", type=int, default=400)
    parser.add_argument("--curobo", action="store_true", help="Enable GPU cuRobo 2.0 multi-seed IK and collision-free wholepath arm planning")
    parser.add_argument("--curobo-device", default="cuda:0", help="CUDA device for cuRobo planning (default: cuda:0)")
    parser.add_argument("--planner-config", type=Path, help="Optional TOML file with a [planner] CuRoboConfig section")
    args = parser.parse_args()
    if args.task != TASK or args.max_steps < 1:
        parser.error(f"Use --task {TASK} and a positive step limit")
    root = source_root(args.native_root, REVISION)
    planner_cfg: CuRoboConfig | None = None
    if args.planner_config is not None:
        with args.planner_config.open("rb") as file:
            raw = tomllib.load(file)
        if "planner" not in raw:
            parser.error("--planner-config must contain a [planner] section")
        planner_cfg = CuRoboConfig.model_validate(raw["planner"]).resolve_paths(args.planner_config.parent)
    elif args.curobo:
        planner_cfg = build_zerith_h1_curobo_config(
            root / "assets" / "urdf" / "Zerith_H1_PRO.urdf",
            device=args.curobo_device,
        )

    def _factory():
        planner = CuRoboMotionPlanner(planner_cfg) if planner_cfg is not None else None
        return ZerithH1(
            root,
            args.run_id,
            args.max_steps,
            seed=args.seed,
            depth=args.depth,
            curobo_planner=planner,
        )

    serve_episode(
        _factory,
        args,
        MUJOCO.integration,
        capabilities=("pose", "published_observations", BASE_MOTION, TORSO_MOTION, GRIPPER_PATH_CHECK),
    )


if __name__ == "__main__":
    main()

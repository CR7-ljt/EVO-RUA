"""Serve one physical AgileX Piper hardware episode through the uniform embodiment runtime."""

from __future__ import annotations

import argparse
from pathlib import Path
import tomllib

from pydantic import BaseModel, ConfigDict, Field

from evoab.embody.piper import HARDWARE
from evoab.embody.piper.cameras import PiperCameraConfig, PiperCameraDriver
from evoab.embody.piper.can_driver import PiperCanConfig, PiperCanDriver
from evoab.embody.runtime import (
    CuRoboConfig,
    CuRoboMotionPlanner,
    RobotEpisodeAdapter,
    run_episode_server,
)

DEFAULT_PORT = 18794


class PiperHardwareConfig(BaseModel):
    """Top-level TOML configuration for an AgileX Piper physical episode."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    arms: PiperCanConfig
    cameras: list[PiperCameraConfig] = Field(default_factory=list)
    planner: CuRoboConfig | None = None


def load_hardware_config(path: Path) -> PiperHardwareConfig:
    raw = tomllib.loads(path.read_text(encoding="utf-8"))
    config = PiperHardwareConfig.model_validate(raw)
    if config.planner is not None:
        return config.model_copy(update={"planner": config.planner.resolve_paths(path.parent)})
    return config


def build_piper_hardware_adapter(
    config: PiperHardwareConfig,
    *,
    episode_id: str,
    task: str,
    instruction: str,
    allow_motion: bool,
    driver: PiperCanDriver | None = None,
    kinematics=None,
    planner=None,
    cameras=None,
) -> RobotEpisodeAdapter:
    can_driver = driver if driver is not None else PiperCanDriver(config.arms, allow_motion=allow_motion)
    camera_driver = None
    planner_model = None
    try:
        camera_driver = cameras if cameras is not None else (
            PiperCameraDriver(config.cameras) if config.cameras else None
        )
        planner_model = planner if planner is not None else (
            CuRoboMotionPlanner(config.planner) if config.planner is not None else None
        )
        kinematics_model = kinematics if kinematics is not None else (
            planner_model
            if (
                planner_model is not None
                and callable(getattr(planner_model, "fk", None))
                and callable(getattr(planner_model, "check_joint_pose_path", None))
            )
            else None
        )
        if kinematics_model is None:
            raise ValueError(
                "AgileX Piper uses unified cuRobo 2.0 for FK/IK and collision checking; "
                "configure [planner] in the hardware TOML or pass a kinematics/planner model"
            )
        return RobotEpisodeAdapter(
            can_driver,
            episode_id=episode_id,
            task=task,
            instruction=instruction,
            kinematics=kinematics_model,
            planner=planner_model,
            cameras=camera_driver,
            workspace=config.arms.workspace,
            feedback_max_age_s=config.arms.feedback_max_age_s,
            identity_metadata={
                "robot": HARDWARE.robot,
                "backend": HARDWARE.backend,
                "sides": list(config.arms.channels),
            },
            allow_motion=allow_motion,
            verify_fk_on_init=False,
        )
    except BaseException:
        try:
            if camera_driver is not None and cameras is None:
                camera_driver.close()
        finally:
            try:
                if planner is None:
                    close_planner = getattr(planner_model, "close", None)
                    if callable(close_planner):
                        close_planner()
            finally:
                if driver is None:
                    can_driver.close()
        raise


def main(argv: list[str] | None = None) -> None:
    def _build(args: argparse.Namespace) -> RobotEpisodeAdapter:
        config = load_hardware_config(args.hardware_config)
        return build_piper_hardware_adapter(
            config,
            episode_id=args.run_id,
            task=args.task,
            instruction=args.instruction,
            allow_motion=args.enable_motion,
        )

    run_episode_server(
        description=__doc__ or "Serve one physical AgileX Piper episode.",
        integration=HARDWARE.integration,
        default_port=DEFAULT_PORT,
        default_task="piper_manipulation",
        default_instruction="Observe the AgileX Piper robot.",
        build_adapter=_build,
        argv=argv,
    )


if __name__ == "__main__":
    main()

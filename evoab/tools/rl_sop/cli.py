"""Run RoboDojo RL_SOP training independently of a robot episode."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from evoab.records import default_runs_root
from evoab.servers.training.jobs import JobUpdate
from evoab.servers.training.worker import BLOCK_SECONDS, DEFAULT_THRESHOLD, TRAINING_SECONDS
from evoab.tools.toolkit import Toolkit

from .provider import NAME, TrainingOptions, TrainingTools


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="evoab rl-sop", description=__doc__, allow_abbrev=False)
    parser.add_argument("setting", type=Path, help="Path to taskname_subname_RLSetting.json")
    parser.add_argument(
        "--stop-success-rate",
        type=float,
        default=DEFAULT_THRESHOLD,
        help=f"Minimum validation success rate per open stage (default: {DEFAULT_THRESHOLD})",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=default_runs_root() / "training",
        help="Directory where the training run folder is created",
    )
    parser.add_argument(
        "--python",
        default=sys.executable,
        help="Python interpreter on the training host (default: current interpreter)",
    )
    parser.add_argument("--device", default="auto", help="PPO compute device (auto, cpu, cuda)")
    parser.add_argument("--seed", type=int, default=0, help="Base seed for scene split, audit, and PPO")
    parser.add_argument(
        "--allow-draft",
        action="store_true",
        help="Allow draft RLSetting smoke runs (>= 2 scenes, >= 1 sample/stage); never accepts synthetic_example",
    )
    parser.add_argument(
        "--budget-seconds",
        type=float,
        default=TRAINING_SECONDS,
        help=f"Total wall-clock training budget in seconds (default: {TRAINING_SECONDS})",
    )
    parser.add_argument(
        "--block-seconds",
        type=float,
        default=BLOCK_SECONDS,
        help=f"Maximum seconds per PPO training block (default: {BLOCK_SECONDS})",
    )
    parser.add_argument(
        "--updates-per-block",
        type=int,
        default=None,
        help="Override PPO updates per curriculum block (default: 8)",
    )
    parser.add_argument(
        "--ppo-n-steps",
        type=int,
        default=None,
        help="Override SB3 PPO rollout buffer n_steps (useful for short smoke runs)",
    )
    parser.add_argument(
        "--poll-interval",
        type=float,
        default=1.0,
        help="Seconds between worker liveness checks (default: 1.0)",
    )
    parser.add_argument(
        "--heartbeat-interval",
        type=float,
        default=300.0,
        help="Seconds between progress heartbeat prints while running (default: 300.0)",
    )
    return parser


def main(argv: list[str]) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    provider: TrainingTools | None = None
    try:
        setting = args.setting.expanduser().resolve(strict=True)
        options = TrainingOptions(
            settings_root=str(setting.parent),
            python=args.python,
            device=args.device,
            seed=args.seed,
            allow_draft=args.allow_draft,
            budget_seconds=args.budget_seconds,
            block_seconds=args.block_seconds,
            updates_per_block=args.updates_per_block,
            ppo_n_steps=args.ppo_n_steps,
        )
        toolkit = Toolkit()
        provider = TrainingTools(options, args.output_dir)
        toolkit.register_tools(provider.get_tools())
        submitted = toolkit.execute_tool(
            NAME,
            {
                "rl_setting_path": setting.name,
                "stop_success_rate": args.stop_success_rate,
                "allow_draft": args.allow_draft,
            },
        )
        print(json.dumps(submitted.to_dict()), flush=True)
        if not submitted.success:
            return 1

        training_id = submitted.extra["training_id"]
        process = provider.processes[training_id]

        def emit(update: JobUpdate) -> None:
            print(json.dumps({"training_id": training_id, "status": update.status, **update.detail}), flush=True)

        terminal = process.wait(
            poll_interval_s=args.poll_interval,
            heartbeat_interval_s=args.heartbeat_interval,
            on_update=emit,
        )
        return 0 if terminal.status == "succeeded" else 1
    except KeyboardInterrupt:
        if provider is not None:
            provider.cancel_all()
        return 130
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")

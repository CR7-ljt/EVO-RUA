"""Isolated training worker process for one RoboDojo RLSetting."""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import signal
import sys
import time
import traceback
from contextlib import contextmanager
from pathlib import Path

from pydantic import ValidationError

from evoab.records.artifacts.run import write_json_atomic

from .curriculum import TrainingProblem, diagnose, train_curriculum
from .settings import input_path, load_setting, split_banks


TRAINING_SECONDS = 5 * 60 * 60
BLOCK_SECONDS = 30 * 60
DEFAULT_THRESHOLD = 0.95


class Budget:
    def __init__(self, deadline: float, *, block_seconds: float = BLOCK_SECONDS):
        self.deadline = self.limit = deadline
        self.block_seconds = float(block_seconds)

    def check(self) -> None:
        if time.monotonic() >= self.limit:
            limit = "Training wall-clock budget" if self.limit == self.deadline else "Training block budget"
            raise TimeoutError(f"{limit} exhausted")

    def arm(self) -> None:
        self.check()
        # The default SIGALRM action also stops a native simulator stuck in C++.
        signal.setitimer(signal.ITIMER_REAL, max(self.limit - time.monotonic(), 1e-6))

    @contextmanager
    def train_block(self):
        self.limit = min(self.deadline, time.monotonic() + self.block_seconds)
        self.arm()
        try:
            yield
            self.check()
        finally:
            self.limit = self.deadline
            remaining = max(0.0, self.deadline - time.monotonic())
            signal.setitimer(signal.ITIMER_REAL, remaining)


def _load_binding(path: Path, source: bytes, setting):
    name = "evoab_prepared_robodojo_adapter"
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise ValueError(f"Could not load the prepared RoboDojo adapter {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    parent = str(path.parent)
    if parent not in sys.path:
        sys.path.insert(0, parent)
    exec(compile(source, str(path), "exec"), module.__dict__)
    return module.make_environment(setting)


def _sha256(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def run(
    directory: Path,
    source_dir: Path,
    deadline: float,
    threshold: float,
    seed: int,
    device: str,
    *,
    allow_draft: bool = False,
    block_seconds: float = BLOCK_SECONDS,
    updates_per_block: int | None = None,
    ppo_n_steps: int | None = None,
) -> int:
    progress_path = directory / "progress.json"
    detail: dict = {
        "status": "running",
        "phase": "loading",
        "stop_success_rate": threshold,
        "allow_draft": allow_draft,
    }

    def update(**changes) -> None:
        detail.update(changes)
        write_json_atomic(progress_path, detail, allow_nan=False, trailing_newline=True)

    budget = Budget(deadline, block_seconds=block_seconds)
    try:
        signal.signal(signal.SIGALRM, signal.SIG_DFL)
        budget.arm()
        update()
        setting_path = directory / "RLSetting.json"
        setting = load_setting(setting_path, source_dir=source_dir, allow_draft=allow_draft)
        banks = split_banks(setting, seed)
        from .ppo import PPOLearner
        from .rollout import Rollout

        adapter = input_path(source_dir, setting.training.adapter)
        adapter_source = adapter.read_bytes()
        adapter_sha = hashlib.sha256(adapter_source).hexdigest()
        binding = _load_binding(adapter, adapter_source, setting)
        try:
            if binding.max_episode_steps < 1:
                raise ValueError("The RoboDojo adapter must declare a positive max_episode_steps")
            max_steps = binding.max_episode_steps
            rollout = Rollout(binding, setting, source_dir, budget.check)
            rollout.audit(seed, update)
            learner_kwargs: dict = {
                "seed": seed,
                "device": device,
                "train_budget": budget.train_block,
                "update": update,
            }
            if updates_per_block is not None:
                learner_kwargs["updates_per_block"] = updates_per_block
            if ppo_n_steps is not None:
                learner_kwargs["n_steps"] = ppo_n_steps
            learner = PPOLearner(rollout, **learner_kwargs)
            scores = train_curriculum(
                setting,
                banks,
                learner,
                threshold=threshold,
                update=update,
                check=budget.check,
            )
            budget.check()
            weights = directory / "policy.zip"
            learner.save(weights)
            policy_format = learner.policy_format()
        finally:
            binding.close()

        budget.check()
        first_stage = setting.stages[0]
        training_rows = banks[first_stage.stage_name].training
        example = next(iter(training_rows.values()))[0]
        initial_state = {
            "entry_stage": first_stage.stage_name,
            "condition": first_stage.entry_condition,
            "example": example.model_dump(mode="json"),
            "state_format": setting.state_format.model_dump(mode="json"),
        }
        actor_io = dict(policy_format)
        if setting.state_format.observation_columns is not None:
            obs_spec = dict(actor_io.get("observation") or {})
            obs_spec["columns"] = list(setting.state_format.observation_columns)
            actor_io["observation"] = obs_spec
        if setting.state_format.action_columns is not None:
            act_spec = dict(actor_io.get("action") or {})
            act_spec["columns"] = list(setting.state_format.action_columns)
            actor_io["action"] = act_spec

        policy_id = f"{setting.task}_{setting.subtask}"
        description = directory / f"{policy_id}.json"
        manifest = {
            "schema_version": 1,
            "status": "draft" if allow_draft and setting.status != "ready" else "ready",
            "policy_id": policy_id,
            "task": setting.task,
            "subtask": setting.subtask,
            "action_primitive": setting.action_primitive,
            "weights": {
                "path": str(weights),
                "format": policy_format["format"],
                "sha256": _sha256(weights),
            },
            "training": {
                "training_id": directory.name,
                "rl_setting_path": str(setting_path),
                "rl_setting_sha256": _sha256(setting_path),
                "setting_status": setting.status,
                "allow_draft": allow_draft,
                "adapter_path": str(adapter),
                "adapter_sha256": adapter_sha,
            },
            "environment": setting.environment.model_dump(mode="json", exclude={"scenes", "sampling"}),
            "actor_io": actor_io,
            "initial_state": initial_state,
            "execution": {
                "max_native_steps": max_steps,
                "success_condition": setting.stages[-1].success_condition,
            },
            "evaluation": {
                "min_success_rate_per_stage": threshold,
                "validation_scene_ids": sorted(
                    {case.scene_id for _, case in banks[first_stage.stage_name].validation}
                ),
                "stages": scores,
                "end_to_end": scores[first_stage.stage_name],
            },
        }
        write_json_atomic(description, manifest, allow_nan=False, trailing_newline=True)
        budget.check()
        update(
            status="succeeded",
            phase="complete",
            model_weights_path=str(weights),
            initial_state=initial_state,
            model_description_path=str(description),
        )
        return 0
    except TimeoutError as error:
        detail.update(status="timed_out", error=str(error))
        update(diagnosis=diagnose(detail))
        return 1
    except Exception as error:
        traceback.print_exc()
        message = str(error).splitlines()[0] if str(error) else type(error).__name__
        if isinstance(error, ValidationError):
            issues = error.errors(include_input=False, include_url=False)
            message = "; ".join(
                f"{'/'.join(map(str, item['loc'])) or 'RLSetting'} — {item['msg']}"
                for item in issues[:3]
            )
        detail.update(status="failed", error=message)
        cause = error.category if isinstance(error, TrainingProblem) else None
        update(diagnosis=diagnose(detail, cause))
        return 1
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", type=Path, required=True)
    parser.add_argument("--source-dir", type=Path, required=True)
    parser.add_argument("--deadline", type=float, required=True)
    parser.add_argument("--threshold", type=float, required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--device", required=True)
    parser.add_argument("--allow-draft", action="store_true")
    parser.add_argument("--block-seconds", type=float, default=BLOCK_SECONDS)
    parser.add_argument("--updates-per-block", type=int, default=None)
    parser.add_argument("--ppo-n-steps", type=int, default=None)
    args = parser.parse_args()
    return run(
        args.directory,
        args.source_dir,
        args.deadline,
        args.threshold,
        args.seed,
        args.device,
        allow_draft=args.allow_draft,
        block_seconds=args.block_seconds,
        updates_per_block=args.updates_per_block,
        ppo_n_steps=args.ppo_n_steps,
    )


if __name__ == "__main__":
    raise SystemExit(main())

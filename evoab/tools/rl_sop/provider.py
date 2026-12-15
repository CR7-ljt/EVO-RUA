"""Model-visible RL_SOP submission tool backed by isolated training workers."""

from __future__ import annotations

import sys
from pathlib import Path

from pydantic import BaseModel, ConfigDict, Field

from evoab.servers.training.jobs import JobUpdate, TrainingProcess, start_training
from evoab.servers.training.worker import BLOCK_SECONDS, DEFAULT_THRESHOLD, TRAINING_SECONDS
from evoab.tools.toolkit import ToolOutput, ToolProvider, ToolSpec, bind_tools, schema


NAME = "RL_SOP"


class TrainingOptions(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)

    settings_root: str = Field(min_length=1)
    python: str = sys.executable
    device: str = "auto"
    seed: int = Field(default=0, ge=0, lt=2**32)
    allow_draft: bool = False
    budget_seconds: float = Field(default=TRAINING_SECONDS, gt=0)
    block_seconds: float = Field(default=BLOCK_SECONDS, gt=0)
    updates_per_block: int | None = Field(default=None, ge=1)
    ppo_n_steps: int | None = Field(default=None, ge=1)


class TrainingTools(ToolProvider):
    provider_id = "rl_sop"

    def __init__(self, options: TrainingOptions, output: Path):
        self.options = options
        self.root = Path(options.settings_root).expanduser().resolve(strict=True)
        if not self.root.is_dir():
            raise ValueError("rl_sop settings_root must be a directory")
        self.output = Path(output)
        self.processes: dict[str, TrainingProcess] = {}

    def get_tools(self):
        spec = ToolSpec(
            NAME,
            "Start training from a prepared RoboDojo RLSetting and its adapter. "
            "Returns an accepted training ID and progress path while the worker runs in isolation.",
            schema(
                {
                    "rl_setting_path": {"type": "string", "minLength": 1},
                    "stop_success_rate": {
                        "type": "number",
                        "exclusiveMinimum": 0,
                        "maximum": 1,
                        "default": DEFAULT_THRESHOLD,
                    },
                    "allow_draft": {
                        "type": "boolean",
                        "default": self.options.allow_draft,
                    },
                },
                ("rl_setting_path",),
            ),
        )
        return bind_tools([spec], provider_id=self.provider_id, handlers={NAME: self.start})

    def start(
        self,
        rl_setting_path: str,
        stop_success_rate: float = DEFAULT_THRESHOLD,
        allow_draft: bool | None = None,
    ) -> ToolOutput:
        path = (self.root / rl_setting_path).resolve()
        if not path.is_relative_to(self.root) or path.suffix != ".json" or not path.is_file():
            return ToolOutput(success=False, error="Choose an RLSetting JSON under settings_root")
        if not 0 < stop_success_rate <= 1:
            return ToolOutput(success=False, error="stop_success_rate must be greater than zero and at most one")
        effective_allow_draft = self.options.allow_draft if allow_draft is None else bool(allow_draft)
        try:
            worker = start_training(
                path,
                self.output,
                threshold=stop_success_rate,
                python=self.options.python,
                device=self.options.device,
                seed=self.options.seed,
                allow_draft=effective_allow_draft,
                budget_seconds=self.options.budget_seconds,
                block_seconds=self.options.block_seconds,
                updates_per_block=self.options.updates_per_block,
                ppo_n_steps=self.options.ppo_n_steps,
            )
        except OSError as error:
            return ToolOutput(success=False, error=f"Unable to start the training worker: {error}")
        self.processes[worker.job_id] = worker
        return ToolOutput(
            extra={
                "training_id": worker.job_id,
                "status": "accepted",
                "progress_path": str(worker.progress),
            }
        )

    def read_job(self, training_id: str) -> JobUpdate:
        if training_id not in self.processes:
            raise KeyError(f"Unknown training_id: {training_id}")
        return self.processes[training_id].read()

    def cancel_all(self) -> None:
        for process in self.processes.values():
            process.cancel()

"""Launch a native training worker and expose a read-only progress snapshot."""

from __future__ import annotations

import json
import os
import signal
import subprocess
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from tempfile import mkdtemp
from typing import Any

from evoab.records.artifacts.run import write_json_atomic

from .curriculum import diagnose
from .worker import BLOCK_SECONDS, TRAINING_SECONDS


@dataclass(frozen=True)
class JobUpdate:
    """Snapshot reported for a running or completed background training process."""

    status: str
    detail: dict[str, Any]


class TrainingProcess:
    def __init__(
        self,
        directory: Path,
        process: Any,
        started: float,
        *,
        budget_seconds: float = TRAINING_SECONDS,
    ):
        self.directory = directory
        self.process = process
        self.started = started
        self.budget_seconds = float(budget_seconds)
        self.cancelled = False

    @property
    def job_id(self) -> str:
        return self.directory.name

    @property
    def progress(self) -> Path:
        return self.directory / "progress.json"

    def done(self) -> bool:
        return self.process.poll() is not None

    def _terminate(self) -> None:
        try:
            os.killpg(self.process.pid, signal.SIGTERM)
            self.process.wait(timeout=3)
        except ProcessLookupError:
            self.process.wait()
        except subprocess.TimeoutExpired:
            try:
                os.killpg(self.process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            self.process.wait()

    def cancel(self) -> None:
        if not self.done():
            self.cancelled = True
            self._terminate()

    def read(self) -> JobUpdate:
        elapsed = time.monotonic() - self.started
        expired = elapsed >= self.budget_seconds and not self.done()
        if expired:
            self._terminate()
        detail = json.loads(self.progress.read_text(encoding="utf-8"))
        status = detail.pop("status")
        detail.update(elapsed_s=round(elapsed, 2), worker_log=str(self.directory / "worker.log"))
        if not self.done():
            for key in ("model_weights_path", "model_description_path", "initial_state"):
                detail.pop(key, None)
            return JobUpdate("running", detail)
        # A receipt is accepted only after the process closed its native binding.
        if self.process.returncode == 0 and status == "succeeded":
            if Path(detail["model_weights_path"]).is_file() and Path(detail["model_description_path"]).is_file():
                return JobUpdate("succeeded", detail)
            detail["error"] = "Training worker exited without both policy artifacts"
        elif status in {"failed", "timed_out"}:
            return JobUpdate(status, detail)

        for key in ("model_weights_path", "model_description_path", "initial_state"):
            detail.pop(key, None)
        if self.cancelled:
            status, error = "cancelled", "Training was cancelled"
        elif expired or self.process.returncode == -signal.SIGALRM:
            status = "timed_out"
            error = (
                "Training wall-clock budget exhausted"
                if elapsed >= self.budget_seconds
                else "Training block timed out"
            )
        else:
            status, error = "failed", detail.get("error", f"Training worker exited with code {self.process.returncode}")
        detail.update(error=error)
        detail["diagnosis"] = diagnose(detail)
        write_json_atomic(self.progress, {"status": status, **detail}, allow_nan=False, trailing_newline=True)
        return JobUpdate(status, detail)

    def wait(
        self,
        *,
        poll_interval_s: float = 1.0,
        heartbeat_interval_s: float = 300.0,
        on_update: Callable[[JobUpdate], None] | None = None,
    ) -> JobUpdate:
        """Poll until the worker exits, emitting periodic heartbeats and the terminal update."""
        last_emit = time.monotonic()
        try:
            while not self.done():
                now = time.monotonic()
                if on_update is not None and now - last_emit >= heartbeat_interval_s:
                    on_update(self.read())
                    last_emit = now
                time.sleep(max(0.02, poll_interval_s))
        except KeyboardInterrupt:
            self.cancel()
            raise
        terminal = self.read()
        if on_update is not None:
            on_update(terminal)
        return terminal


def start_training(
    setting: Path,
    output: Path,
    *,
    threshold: float,
    python: str,
    seed: int,
    device: str,
    allow_draft: bool = False,
    budget_seconds: float = TRAINING_SECONDS,
    block_seconds: float = BLOCK_SECONDS,
    updates_per_block: int | None = None,
    ppo_n_steps: int | None = None,
) -> TrainingProcess:
    contents = setting.read_bytes()
    output.mkdir(parents=True, exist_ok=True)
    directory = Path(mkdtemp(prefix="rl-", dir=output)).resolve()
    (directory / "RLSetting.json").write_bytes(contents)
    write_json_atomic(directory / "progress.json", {"status": "running", "phase": "starting"})
    started = time.monotonic()
    env = os.environ.copy()
    env["PYTHONPATH"] = os.pathsep.join(
        filter(None, (str(Path(__file__).resolve().parents[3]), env.get("PYTHONPATH")))
    )
    cmd = [
        python,
        "-m",
        "evoab.servers.training.worker",
        "--directory",
        str(directory),
        "--source-dir",
        str(setting.parent),
        "--deadline",
        str(started + budget_seconds),
        "--threshold",
        str(threshold),
        "--seed",
        str(seed),
        "--device",
        device,
        "--block-seconds",
        str(block_seconds),
    ]
    if allow_draft:
        cmd.append("--allow-draft")
    if updates_per_block is not None:
        cmd.extend(["--updates-per-block", str(updates_per_block)])
    if ppo_n_steps is not None:
        cmd.extend(["--ppo-n-steps", str(ppo_n_steps)])
    with (directory / "worker.log").open("wb") as log:
        try:
            process = subprocess.Popen(
                cmd,
                cwd=setting.parent,
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        except OSError as error:
            write_json_atomic(directory / "progress.json", {"status": "failed", "error": str(error)})
            raise
    return TrainingProcess(directory, process, started, budget_seconds=budget_seconds)

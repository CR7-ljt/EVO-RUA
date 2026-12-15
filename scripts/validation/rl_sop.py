"""Validate RL_SOP training engine, draft/ready contracts, and CLI offline with fixtures."""

from __future__ import annotations

import json
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from collections import Counter
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

from pydantic import ValidationError

from evoab.records.artifacts.run import write_json_atomic
from evoab.servers.training import worker
from evoab.servers.training.jobs import TrainingProcess
from evoab.servers.training.settings import load_setting, split_banks
from evoab.tools.rl_sop.provider import NAME, TrainingOptions, TrainingTools
from evoab.tools.toolkit import Toolkit


ROOT = Path(__file__).resolve().parents[2]
TEMPLATE = ROOT / "docs/agent_skills/environment-setting-code/assets/stack_bowls_place_bowl_RLSetting.json"

ADAPTER = '''
import numpy as np
from evoab.servers.training.evaluation import EvaluationStart
from evoab.servers.training.rollout import StageSignals

class Fixture:
    max_episode_steps = 5

    def __init__(self, setting):
        self.indices = {stage.stage_name: i for i, stage in enumerate(setting.stages)}

    def restore(self, scene, sample, snapshot, seed):
        self.index = (sample.sample_id - 1) // 1000
        return np.array([self.index], dtype=np.float32), EvaluationStart(
            scene.scene_id, sample.sample_id, sample.reset_ref or "", seed
        )

    def signals(self, stage):
        index = self.indices[stage.stage_name]
        return StageSignals(self.index == index, self.index == index + 1, False)

    def step(self, action):
        self.index += 1
        return np.array([self.index], dtype=np.float32), False, False

    def close(self):
        pass

def make_environment(setting):
    return Fixture(setting)
'''


class FixtureLearner:
    rounds: list[int] = []

    def __init__(self, rollout, **kwargs):
        self.rollout = rollout
        self.cases: Counter = Counter()

    def train_block(self, start, bank):
        self.rounds.append(start)
        self.cases.clear()
        return {"min_reward": 0.0, "max_reward": 1.0}

    def evaluate(self, start, sample, case):
        self.rollout.reset(start, sample, case)
        self.cases[start] += 1
        # Simulate a regression on stage 2 during round 2 so curriculum retakes it before promotion.
        if self.rounds == [2, 1] and start == 2:
            return case, "timeout", start
        if len(self.cases) and self.cases[start] % 20 == 0:
            return case, "timeout", start
        while True:
            _, _, outcome = self.rollout.step(None)
            if outcome is not None:
                return case, outcome, self.rollout.index

    def save(self, path: Path) -> None:
        path.write_bytes(b"fixture weights")

    def policy_format(self) -> dict:
        return {
            "algorithm": "ppo",
            "format": "fixture",
            "observation": {"shape": [16], "dtype": "float32", "stage_one_hot": [s.stage_name for s in self.rollout.stages]},
            "action": {"shape": [7], "dtype": "float32"},
        }


class RLSOP(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name).resolve()

    def _base_setting(self, *, status: str = "ready", scene_count: int = 20, per_stage: int = 50) -> dict:
        data = json.loads(TEMPLATE.read_text(encoding="utf-8"))
        data["status"] = status
        data["action_primitive"] = "place_object"
        data["state_format"]["source"] = "fixture"
        data["state_format"]["observation_columns"] = [
            "ee_minus_anchor_x_m", "ee_minus_anchor_y_m", "ee_minus_anchor_z_m",
            "ee_roll_rad", "ee_pitch_rad", "ee_yaw_rad",
            "gripper_open_fraction",
            "joint_1_rad", "joint_2_rad", "joint_3_rad",
            "joint_4_rad", "joint_5_rad", "joint_6_rad",
        ]
        data["state_format"]["action_columns"] = [
            "dx_m", "dy_m", "dz_m", "droll_rad", "dpitch_rad", "dyaw_rad", "gripper_target_fraction",
        ]
        data["training"]["adapter"] = "adapter.py"
        scenes = []
        for idx in range(1, scene_count + 1):
            scenes.append(
                {
                    "scene_id": f"scene_{idx:03d}",
                    "object_poses": {
                        "bowl0": [round(-0.18 + 0.004 * idx, 6), -0.155, 0.78, 0.0, 0.0, 0.0, 1.0],
                        "bowl1": [round(0.08 + 0.004 * idx, 6), -0.139, 0.78, 0.0, 0.0, 0.0, 1.0],
                    },
                }
            )
        data["environment"]["scenes"] = scenes
        data["environment"]["sampling"] = {
            "scene_count": scene_count,
            "per_scene_per_stage": {
                "start_states": per_stage,
                "terminal_states": per_stage,
            },
        }
        arm_vec = [0.0, 0.1, 0.2, 0.0, 0.0, 0.0, 0.5]
        for stage_idx, stage in enumerate(data["stages"]):
            starts = []
            terminals = []
            for s_idx, scene in enumerate(scenes):
                sid = scene["scene_id"]
                for k in range(per_stage):
                    offset = s_idx * per_stage + k + 1
                    starts.append(
                        {
                            "sample_id": stage_idx * 1000 + offset,
                            "scene_id": sid,
                            "left_arm": arm_vec,
                            "right_arm": arm_vec,
                            "reset_ref": "snapshot.json",
                        }
                    )
                    terminals.append(
                        {
                            "sample_id": (stage_idx + 1) * 1000 + offset,
                            "scene_id": sid,
                            "left_arm": arm_vec,
                            "right_arm": arm_vec,
                            "reset_ref": "snapshot.json",
                        }
                    )
            stage["start_states"] = starts
            stage["terminal_states"] = terminals
        return data

    def prepare(self, *, status: str = "ready", scene_count: int = 20, per_stage: int = 50) -> Path:
        data = self._base_setting(status=status, scene_count=scene_count, per_stage=per_stage)
        (self.root / "adapter.py").write_text(ADAPTER, encoding="utf-8")
        (self.root / "snapshot.json").write_text("{}", encoding="utf-8")
        setting = self.root / "RLSetting.json"
        write_json_atomic(setting, data)
        return setting

    def test_fixed_scene_banks_ready(self):
        setting = load_setting(self.prepare())
        left = split_banks(setting, 7)
        self.assertEqual(left, split_banks(setting, 7))
        for bank in left.values():
            holdout = {case.scene_id for _, case in bank.validation}
            self.assertEqual((len(holdout), len(bank.validation), len(bank.training)), (4, 200, 16))
            self.assertFalse(holdout.intersection(bank.training))

    def test_draft_validation_gate_and_allow_draft_smoke(self):
        draft_path = self.prepare(status="draft", scene_count=2, per_stage=5)
        with self.assertRaises(ValidationError):
            load_setting(draft_path, allow_draft=False)

        setting = load_setting(draft_path, allow_draft=True)
        self.assertEqual(setting.status, "draft")
        self.assertEqual(setting.action_primitive, "place_object")
        banks = split_banks(setting, 7)
        for bank in banks.values():
            holdout = {case.scene_id for _, case in bank.validation}
            self.assertEqual((len(holdout), len(bank.validation), len(bank.training)), (1, 5, 1))
            self.assertFalse(holdout.intersection(bank.training))

        # Synthetic examples must remain rejected even when allow_draft=True.
        synth_data = self._base_setting(status="draft", scene_count=2, per_stage=5)
        synth_data["state_format"]["source"] = "synthetic_example"
        synth_path = self.root / "synthetic.json"
        write_json_atomic(synth_path, synth_data)
        with self.assertRaises(ValidationError):
            load_setting(synth_path, allow_draft=True)

    def test_worker_retakes_later_stage_and_propagates_step2_metadata(self):
        self.prepare()
        FixtureLearner.rounds.clear()
        ppo = ModuleType("evoab.servers.training.ppo")
        ppo.PPOLearner = FixtureLearner
        with patch.dict("sys.modules", {ppo.__name__: ppo}):
            code = worker.run(self.root, self.root, time.monotonic() + 30, 0.95, 7, "cpu")
        self.assertEqual(code, 0)
        self.assertEqual(FixtureLearner.rounds, [2, 1, 1, 0])
        status = json.loads((self.root / "progress.json").read_text(encoding="utf-8"))
        descriptor = json.loads(Path(status["model_description_path"]).read_text(encoding="utf-8"))
        self.assertEqual(descriptor["status"], "ready")
        self.assertEqual(descriptor["action_primitive"], "place_object")
        self.assertEqual(len(descriptor["actor_io"]["observation"]["columns"]), 13)
        self.assertEqual(len(descriptor["actor_io"]["action"]["columns"]), 7)
        self.assertEqual(descriptor["initial_state"]["entry_stage"], "align_above")
        self.assertTrue(Path(status["model_weights_path"]).is_file())
        self.assertEqual([score["success_rate"] for score in descriptor["evaluation"]["stages"].values()], [0.95] * 3)

    def test_worker_allow_draft_marks_manifest_draft(self):
        self.prepare(status="draft", scene_count=2, per_stage=5)
        FixtureLearner.rounds.clear()
        ppo = ModuleType("evoab.servers.training.ppo")
        ppo.PPOLearner = FixtureLearner
        with patch.dict("sys.modules", {ppo.__name__: ppo}):
            code = worker.run(
                self.root,
                self.root,
                time.monotonic() + 30,
                0.95,
                7,
                "cpu",
                allow_draft=True,
            )
        self.assertEqual(code, 0)
        status = json.loads((self.root / "progress.json").read_text(encoding="utf-8"))
        descriptor = json.loads(Path(status["model_description_path"]).read_text(encoding="utf-8"))
        self.assertEqual(descriptor["status"], "draft")
        self.assertTrue(descriptor["training"]["allow_draft"])
        self.assertEqual(descriptor["training"]["setting_status"], "draft")
        self.assertEqual(descriptor["action_primitive"], "place_object")

    def test_tool_submission_and_wait_reports_rejected_draft(self):
        draft = self.root / "draft.json"
        draft.write_bytes(TEMPLATE.read_bytes())
        toolkit = Toolkit()
        provider = TrainingTools(TrainingOptions(settings_root=str(self.root)), self.root / "runs")
        toolkit.register_tools(provider.get_tools())
        result = toolkit.execute_tool(NAME, {"rl_setting_path": draft.name})
        self.assertTrue(result.success)
        self.assertEqual(result.extra["status"], "accepted")
        self.assertNotIn("model_weights_path", result.extra)

        training_id = result.extra["training_id"]
        updates = []
        terminal = provider.processes[training_id].wait(poll_interval_s=0.05, heartbeat_interval_s=10.0, on_update=updates.append)
        self.assertEqual(terminal.status, "failed")
        self.assertNotIn("model_weights_path", terminal.detail)
        self.assertEqual(updates[-1].status, "failed")

    def test_exhausted_wall_clock_keeps_diagnostics_without_weights(self):
        write_json_atomic(self.root / "progress.json", {"status": "running", "phase": "training", "start_stage": "seat"})
        process = SimpleNamespace(returncode=-signal.SIGALRM, poll=lambda: -signal.SIGALRM)
        job = TrainingProcess(self.root, process, time.monotonic() - worker.TRAINING_SECONDS)
        result = job.read()
        self.assertEqual(result.status, "timed_out")
        self.assertIn("budget", result.detail["error"])
        self.assertEqual(result.detail["diagnosis"]["evidence"]["stage_design"]["stage"], "seat")
        self.assertNotIn("model_weights_path", result.detail)

    def test_boundary_audit_identifies_terminal_and_reward_errors(self):
        self.prepare()
        ppo = ModuleType("evoab.servers.training.ppo")
        ppo.PPOLearner = FixtureLearner
        signals = "StageSignals(self.index == index, self.index == index + 1, False)"
        cases = {
            "terminal_state_sampling": "StageSignals(self.index == index, False, False)",
            "reward_design": "StageSignals(self.index == index, self.index == index + 1, False, float('nan'))",
        }
        for category, replacement in cases.items():
            with self.subTest(category=category), patch.dict("sys.modules", {ppo.__name__: ppo}):
                (self.root / "adapter.py").write_text(ADAPTER.replace(signals, replacement), encoding="utf-8")
                with patch.object(worker.traceback, "print_exc"):
                    code = worker.run(self.root, self.root, time.monotonic() + 30, 0.95, 7, "cpu")
                status = json.loads((self.root / "progress.json").read_text(encoding="utf-8"))
                self.assertEqual((code, status["status"], status["diagnosis"]["cause"]), (1, "failed", category))
                self.assertNotIn("model_weights_path", status)

    def test_cli_help_runs_offline_without_sb3(self):
        proc = subprocess.run(
            [sys.executable, "-m", "evoab.cli", "rl-sop", "--help"],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)
        self.assertIn("--allow-draft", proc.stdout)
        self.assertIn("--stop-success-rate", proc.stdout)


if __name__ == "__main__":
    unittest.main(verbosity=2)

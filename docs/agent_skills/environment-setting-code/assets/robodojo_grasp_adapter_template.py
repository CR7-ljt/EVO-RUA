"""Reference RoboDojo training adapter template for static tabletop grasping.

Implements docs/benchmarks.md#robodojo-training:
- Observation (13D float32 Box, anchor-relative, zero privileged simulator internals):
    [ee_pos - anchor_pos (3), ee_rpy (3), gripper_opening (1), arm_joint_pos (6)]
- Action (7D float32 Box, single-arm relative EEF delta + gripper target):
    [dx, dy, dz, droll, dpitch, dyaw, gripper_target]
- Lightweight JSON state snapshots (reset_ref) supporting both on-surface and
  suspended mid-air grasp restoration without dropping held objects.

All simulator/ML runtime imports stay inside methods so importing this file for
offline validation does not require Isaac Sim, PyTorch, or Gymnasium.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any


MAX_POS_DELTA_M = 0.02
MAX_ROT_DELTA_RAD = 0.15

# Relative stage acceptance/failure thresholds (relative to object, gripper, or support surface)
APPROACH_XY_TOL_M = 0.025
APPROACH_Z_MIN_M = 0.06
APPROACH_Z_MAX_M = 0.14
OPEN_GRIPPER_MIN = 0.85
GRASP_DIST_TOL_M = 0.045
GRASP_OPENING_MIN = 0.12
GRASP_OPENING_MAX = 0.88
GRASP_EMPTY_MAX = 0.08
LIFT_CLEARANCE_MIN_M = 0.08
SLIP_DIST_MAX_M = 0.065
DROP_BELOW_SUPPORT_M = 0.05
KNOCK_DISP_MAX_M = 0.035

DEFAULT_ANCHOR_NOISE_STD_M = 0.004


@dataclass(frozen=True)
class StageSignals:
    entry: bool
    success: bool
    failure: bool
    reward: float | None = None


@dataclass(frozen=True)
class EvaluationStart:
    scene_id: str
    sample_id: int
    reset_ref: str
    seed: int


def _quat_wxyz_to_rpy(q: Any) -> Any:
    import numpy as np

    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return np.array([roll, pitch, yaw], dtype=np.float32)


def _rpy_to_quat_wxyz(rpy: Any) -> Any:
    import numpy as np

    r, p, y = float(rpy[0]), float(rpy[1]), float(rpy[2])
    cr, sr = math.cos(r * 0.5), math.sin(r * 0.5)
    cp, sp = math.cos(p * 0.5), math.sin(p * 0.5)
    cy, sy = math.cos(y * 0.5), math.sin(y * 0.5)
    return np.array(
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ],
        dtype=np.float64,
    )


def _quat_mul_wxyz(a: Any, b: Any) -> Any:
    import numpy as np

    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ],
        dtype=np.float64,
    )


def _quat_conj_wxyz(q: Any) -> Any:
    import numpy as np

    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=np.float64)


def _quat_rotate(q: Any, v: Any) -> Any:
    import numpy as np

    qv = np.array([0.0, v[0], v[1], v[2]], dtype=np.float64)
    return _quat_mul_wxyz(_quat_mul_wxyz(q, qv), _quat_conj_wxyz(q))[1:]


def _wrap_angle(angle_rad: float) -> float:
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def _to_numpy(val: Any) -> Any:
    import numpy as np

    if hasattr(val, "detach"):
        return val.detach().cpu().numpy().astype(np.float64)
    return np.asarray(val, dtype=np.float64)


class RoboDojoGraspBinding:
    """Isolated RoboDojo training binding for static tabletop single-arm grasping."""

    max_episode_steps: int = 80

    def __init__(
        self,
        setting: Any,
        *,
        native_root: Path | str | None = None,
        output_dir: Path | str | None = None,
        app: Any = None,
        active_arm: str = "left",
        target_object_label: str = "block_0",
        anchor_noise_std_m: float = DEFAULT_ANCHOR_NOISE_STD_M,
    ) -> None:
        import gymnasium as gym
        import numpy as np

        root_val = native_root or os.environ.get("ROBODOJO_NATIVE_ROOT")
        if not root_val:
            raise ValueError(
                "Specify native_root or set ROBODOJO_NATIVE_ROOT to the local RoboDojo native directory."
            )

        self.setting = setting
        self.native_root = Path(root_val).resolve()
        self.output_dir = Path(output_dir or Path.cwd() / "_binding_runtime").resolve()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.anchor_noise_std_m = float(anchor_noise_std_m)
        self.slot = 0
        self.active_arm = active_arm
        self.target_object_label = target_object_label

        # 13D float32 anchor-relative observation:
        # [ee_pos - anchor_pos (3), ee_rpy (3), gripper_opening (1), arm_joints (6)]
        low_obs = np.array(
            [-1.5, -1.5, -1.5, -math.pi, -math.pi, -math.pi, 0.0, *([-10.0] * 6)],
            dtype=np.float32,
        )
        high_obs = np.array(
            [1.5, 1.5, 1.5, math.pi, math.pi, math.pi, 1.0, *([10.0] * 6)],
            dtype=np.float32,
        )
        self.observation_space = gym.spaces.Box(low=low_obs, high=high_obs, dtype=np.float32)

        # 7D float32 relative EEF delta + gripper target
        low_act = np.array(
            [-MAX_POS_DELTA_M] * 3 + [-MAX_ROT_DELTA_RAD] * 3 + [0.0],
            dtype=np.float32,
        )
        high_act = np.array(
            [MAX_POS_DELTA_M] * 3 + [MAX_ROT_DELTA_RAD] * 3 + [1.0],
            dtype=np.float32,
        )
        self.action_space = gym.spaces.Box(low=low_act, high=high_act, dtype=np.float32)

        self._owns_app = app is None
        if app is None:
            from isaaclab.app import AppLauncher

            kit_gpu = int(os.environ.get("ROBODOJO_KIT_GPU", os.environ.get("ROBODOJO_GPU", "0")))
            kit_args = (
                "--/renderer/multiGpu/enabled=false --/renderer/multiGpu/autoEnable=false "
                f"--/renderer/activeGpu={kit_gpu} --/physics/cudaDevice=0"
            )
            self.app = AppLauncher(
                headless=True,
                enable_cameras=True,
                device="cuda:0",
                kit_args=kit_args,
            ).app
        else:
            self.app = app

        from robodojo_x5 import native_compat
        from robodojo_x5.kinematics import grasp_pose, native_opening, physical_opening

        self._grasp_pose_fn = grasp_pose
        self._native_opening_fn = native_opening
        self._physical_opening_fn = physical_opening

        task_name = (
            setting["environment"]["task_scene"]
            if isinstance(setting, dict)
            else setting.environment.task_scene
        )
        self.env = native_compat.create_native(task_name, self.app, self.output_dir, root=self.native_root)
        self.env.reset(seed=[0])

        self.robots: dict[str, Any] = {}
        self.robot_art: dict[str, Any] = {}
        self.gripper_limits: dict[str, tuple[float, float]] = {}
        for idx, robot in enumerate(self.env.robot_manager.robot_list):
            if robot.robot_type != "arm":
                continue
            side = (
                "left"
                if "left" in robot.robot_name.lower() or "left" in robot.arm_name.lower()
                else "right"
            )
            self.robots[side] = robot
            self.robot_art[side] = self.env.robot_manager.robot_key[idx]
            lo, hi = float(robot.gripper_scale[0]), float(robot.gripper_scale[1])
            self.gripper_limits[side] = (min(lo, hi), max(lo, hi))

        self.env_origin = _to_numpy(self.env.robot_manager.scene.env_origins[self.slot])
        self._objects = dict(self.env.scene_manager._rigid_and_dynamic_objects[self.slot])
        self.target_key = self._find_target_key()
        self.support_z = float(self.get_object_pose(self.target_key)[2])
        self._episode_obj_init_pos = self.get_object_pose(self.target_key)[:3].copy()
        self._commanded_gripper = {"left": 1.0, "right": 1.0}
        self._rng = np.random.default_rng(0)
        self._steps = 0

    def _find_target_key(self) -> str:
        for key, obj in self._objects.items():
            label = getattr(obj, "label", "") or ""
            if label == self.target_object_label or self.target_object_label in key:
                return key
        raise KeyError(
            f"Target object {self.target_object_label!r} not found in {sorted(self._objects)}"
        )

    def list_rigid_keys(self) -> list[str]:
        return sorted(self._objects.keys())

    def get_object_pose(self, key: str) -> Any:
        import numpy as np

        pos, ori = self._objects[key].get_local_pose()
        return np.concatenate([_to_numpy(pos).reshape(3), _to_numpy(ori).reshape(4)])

    def set_object_pose(self, key: str, pose_7d: Any) -> None:
        import numpy as np
        import torch

        obj = self._objects[key]
        pos = np.asarray(pose_7d[:3], dtype=np.float32)
        quat = np.asarray(pose_7d[3:7], dtype=np.float32)
        quat = quat / max(float(np.linalg.norm(quat)), 1e-8)
        obj.set_local_pose(translation=pos, orientation=quat)
        try:
            obj.set_linear_velocity(torch.zeros(3, dtype=torch.float32))
            obj.set_angular_velocity(torch.zeros(3, dtype=torch.float32))
        except Exception:
            pass

    def get_arm_joints(self, side: str) -> Any:
        return _to_numpy(self.env.robot_manager.get_joint(self.robots[side])[self.slot]).reshape(6)

    def get_gripper_opening(self, side: str) -> float:
        robot = self.robots[side]
        raw_val = float(self.env.robot_manager.get_end_effector_real_val(robot)[self.slot][0])
        return float(self._physical_opening_fn(robot, self.gripper_limits[side], raw_val))

    def get_eef_grasp_pose(self, side: str) -> Any:
        import numpy as np

        link_pose = self.env.robot_manager.get_real_endpose(self.robots[side], is_relative=True)[self.slot]
        grasp = self._grasp_pose_fn(link_pose)
        return np.concatenate(
            [
                np.asarray(grasp["position"], dtype=np.float64),
                np.asarray(grasp["quaternion_wxyz"], dtype=np.float64),
            ]
        )

    @staticmethod
    def _gripper_fraction_to_raw(robot: Any, fraction: float) -> list[float]:
        val = float(min(1.0, max(0.0, fraction)))
        lo, hi = float(robot.gripper_scale[0]), float(robot.gripper_scale[1])
        raw = val * (hi - lo) + lo if robot.gripper_move["sign"] == 1 else (1.0 - val) * (hi - lo) + lo
        mimic = robot.gripper_move["mimic"]
        return [raw, raw * mimic[1] + mimic[2]]

    def teleport_arm_state(self, side: str, joints_6: Any, gripper_open: float) -> None:
        import torch

        robot = self.robots[side]
        art = self.robot_art[side]
        jpos = art.data.joint_pos.clone()
        jvel = torch.zeros_like(art.data.joint_vel)

        for idx, joint_idx in enumerate(robot.arm_joint_indices):
            jpos[self.slot, joint_idx] = float(joints_6[idx])
        grip_vals = self._gripper_fraction_to_raw(robot, float(gripper_open))
        for idx, joint_idx in enumerate(robot.gripper_joint_indices):
            jpos[self.slot, joint_idx] = float(grip_vals[min(idx, len(grip_vals) - 1)])

        art.write_joint_state_to_sim(jpos, jvel)
        art.set_joint_position_target(jpos)
        self._commanded_gripper[side] = float(gripper_open)

    def sync_control_targets(self) -> None:
        from env.robot_manager.control_manager import MetaControl

        manager = self.env.robot_manager
        state_dict: dict[str, Any] = {}
        for side, robot in self.robots.items():
            joints = self.get_arm_joints(side).tolist()
            grip_vals = self._gripper_fraction_to_raw(robot, self._commanded_gripper[side])
            state_dict[manager.process_name(robot.arm_name)] = {
                "position": joints,
                "velocity": [0.0] * len(joints),
            }
            state_dict[manager.process_name(robot.gripper_name)] = {
                "position": grip_vals,
                "velocity": [0.0, 0.0],
            }
        manager.control_manager.update_prev_control(self.slot, MetaControl(state_dict))

    def step_joints(
        self,
        left_joints: Any,
        left_grip: float,
        right_joints: Any | None = None,
        right_grip: float | None = None,
    ) -> None:
        import numpy as np

        if right_joints is None:
            right_joints = self.get_arm_joints("right")
        if right_grip is None:
            right_grip = self._commanded_gripper["right"]
        # Clear task-level episode termination so custom subtask layouts keep stepping.
        self.env.end_flag[self.slot] = False
        self.env.take_action_cnt[self.slot] = 0
        manager = self.env.robot_manager
        action: dict[str, Any] = {}
        for side, joints, grip in (("left", left_joints, left_grip), ("right", right_joints, right_grip)):
            robot = self.robots[side]
            action[manager.process_name(robot.arm_name)] = np.asarray(joints, dtype=float).tolist()
            action[manager.process_name(robot.gripper_name)] = [
                float(self._native_opening_fn(robot, self.gripper_limits[side], float(grip)))
            ]
        self.env.take_action(action)
        self.env.end_flag[self.slot] = False
        self._commanded_gripper["left"] = float(left_grip)
        self._commanded_gripper["right"] = float(right_grip)

    def solve_grasp_pose_ik(self, side: str, target_grasp_7d: Any, current_joints: Any | None = None) -> Any:
        import numpy as np
        from robodojo_x5.kinematics import native_pose

        robot = self.robots[side]
        if current_joints is None:
            current_joints = self.get_arm_joints(side)
        t_native = native_pose(target_grasp_7d[:3], target_grasp_7d[3:7])
        res = self.env.robot_manager.solve_ik(target_pose=t_native, env_idx=self.slot, robot=robot)
        if res.get("status") == "Success":
            q = np.asarray(res["joint_value"], dtype=np.float64).reshape(6)
            for idx in range(5):
                while q[idx] - current_joints[idx] > math.pi:
                    q[idx] -= 2.0 * math.pi
                while q[idx] - current_joints[idx] < -math.pi:
                    q[idx] += 2.0 * math.pi
            if np.isfinite(q).all() and np.max(np.abs(q)) < 3.15:
                return q
        return None

    def _measure_obs(self, *, add_noise: bool = True) -> Any:
        import numpy as np

        grasp = self.get_eef_grasp_pose(self.active_arm)
        obj_pos = self.get_object_pose(self.target_key)[:3]
        anchor = (
            obj_pos + self._rng.normal(0.0, self.anchor_noise_std_m, size=3)
            if (add_noise and self.anchor_noise_std_m > 0)
            else obj_pos
        )
        rel_pos = (grasp[:3] - anchor).astype(np.float32)
        ee_rpy = _quat_wxyz_to_rpy(grasp[3:7])
        grip = np.array([self.get_gripper_opening(self.active_arm)], dtype=np.float32)
        joints = self.get_arm_joints(self.active_arm).astype(np.float32)
        return np.concatenate([rel_pos, ee_rpy, grip, joints]).astype(np.float32)

    def save_snapshot(self, path: Path, *, grasp_hold: bool = False) -> dict[str, Any]:
        import numpy as np

        path.parent.mkdir(parents=True, exist_ok=True)
        obj_poses = {key: self.get_object_pose(key).tolist() for key in self.list_rigid_keys()}
        snap: dict[str, Any] = {
            "schema_version": 1,
            "target_key": self.target_key,
            "support_z": self.support_z,
            "object_poses": obj_poses,
            "left_arm_joints": self.get_arm_joints("left").tolist(),
            "right_arm_joints": self.get_arm_joints("right").tolist(),
            "left_gripper_open": float(self._commanded_gripper["left"]),
            "right_gripper_open": float(self._commanded_gripper["right"]),
            "left_gripper_actual": float(self.get_gripper_opening("left")),
            "right_gripper_actual": float(self.get_gripper_opening("right")),
            "grasp_hold": bool(grasp_hold),
        }
        if grasp_hold:
            ee = self.get_eef_grasp_pose(self.active_arm)
            obj = self.get_object_pose(self.target_key)
            q_inv = _quat_conj_wxyz(ee[3:7])
            rel_p = _quat_rotate(q_inv, obj[:3] - ee[:3])
            rel_q = _quat_mul_wxyz(q_inv, obj[3:7])
            snap["target_rel_to_ee"] = np.concatenate([rel_p, rel_q]).tolist()
        path.write_text(json.dumps(snap, indent=2) + "\n", encoding="utf-8")
        return snap

    def restore(
        self,
        scene: Any,
        sample: Any,
        snapshot: Path | None,
        seed: int,
    ) -> tuple[Any, EvaluationStart]:
        import numpy as np

        self._rng = np.random.default_rng(int(seed))
        self._steps = 0

        scene_id = scene["scene_id"] if isinstance(scene, dict) else scene.scene_id
        sample_id = sample["sample_id"] if isinstance(sample, dict) else sample.sample_id
        reset_ref = (sample.get("reset_ref") if isinstance(sample, dict) else sample.reset_ref) or ""

        if snapshot is not None and Path(snapshot).is_file():
            snap = json.loads(Path(snapshot).read_text(encoding="utf-8"))
            self.support_z = float(snap.get("support_z", self.support_z))
            left_j = np.asarray(snap["left_arm_joints"], dtype=np.float64)
            right_j = np.asarray(snap["right_arm_joints"], dtype=np.float64)
            left_g = float(snap["left_gripper_open"])
            right_g = float(snap["right_gripper_open"])
            grasp_hold = bool(snap.get("grasp_hold", False))

            if grasp_hold and "target_rel_to_ee" in snap:
                sample_left = sample["left_arm"] if isinstance(sample, dict) else sample.left_arm
                hold_opening = float(snap.get("left_gripper_actual", sample_left[6]))
                # Position fingers right around the held object instead of wide open (1.0)
                # so suspended mid-air objects do not fall before closing completes.
                init_left_g = float(np.clip(hold_opening + 0.01, 0.0, 1.0))
            else:
                init_left_g = left_g

            self.teleport_arm_state("left", left_j, init_left_g)
            self.teleport_arm_state("right", right_j, right_g)
            self.sync_control_targets()
            for _ in range(4):
                self.env.sim_step(render=False)

            for key, pose in snap["object_poses"].items():
                if key in self._objects:
                    self.set_object_pose(key, np.asarray(pose, dtype=np.float64))

            if grasp_hold and "target_rel_to_ee" in snap:
                ee = self.get_eef_grasp_pose(self.active_arm)
                rel = np.asarray(snap["target_rel_to_ee"], dtype=np.float64)
                world_p = ee[:3] + _quat_rotate(ee[3:7], rel[:3])
                world_q = _quat_mul_wxyz(ee[3:7], rel[3:7])
                self.set_object_pose(self.target_key, np.concatenate([world_p, world_q]))
                self._commanded_gripper["left"] = 0.0
                self.sync_control_targets()
                for _ in range(6):
                    self.step_joints(left_j, 0.0, right_j, right_g)
            else:
                self._commanded_gripper["left"] = left_g
                self.sync_control_targets()
                for _ in range(6):
                    self.env.sim_step(render=False)
        else:
            obj_poses = scene["object_poses"] if isinstance(scene, dict) else scene.object_poses
            left_arr = np.asarray(
                sample["left_arm"] if isinstance(sample, dict) else sample.left_arm,
                dtype=np.float64,
            )
            right_arr = np.asarray(
                sample["right_arm"] if isinstance(sample, dict) else sample.right_arm,
                dtype=np.float64,
            )
            self.teleport_arm_state("left", left_arr[:6], float(left_arr[6]))
            self.teleport_arm_state("right", right_arr[:6], float(right_arr[6]))
            self.sync_control_targets()
            for key, pose in obj_poses.items():
                if key in self._objects:
                    p = np.asarray(pose, dtype=np.float64)
                    self.set_object_pose(
                        key,
                        np.array([p[0], p[1], p[2], p[6], p[3], p[4], p[5]], dtype=np.float64),
                    )
            for _ in range(6):
                self.env.sim_step(render=False)

        req_left = np.asarray(
            sample["left_arm"] if isinstance(sample, dict) else sample.left_arm,
            dtype=np.float64,
        )[:6]
        actual_left = self.get_arm_joints("left")
        max_err = float(np.max(np.abs(actual_left - req_left)))
        if max_err > 0.15:
            raise ValueError(f"Left arm joint restore error too large: max_err={max_err:.3f} rad")

        self._episode_obj_init_pos = self.get_object_pose(self.target_key)[:3].copy()
        obs = self._measure_obs(add_noise=False)
        return obs, EvaluationStart(
            scene_id=scene_id,
            sample_id=int(sample_id),
            reset_ref=str(reset_ref),
            seed=int(seed),
        )

    def signals(self, stage: Any) -> StageSignals:
        import numpy as np

        name = stage["stage_name"] if isinstance(stage, dict) else stage.stage_name
        ee = self.get_eef_grasp_pose(self.active_arm)
        obj = self.get_object_pose(self.target_key)
        grip_open = self.get_gripper_opening(self.active_arm)
        cmd_closed = self._commanded_gripper[self.active_arm] <= 0.2

        xy_err = float(np.linalg.norm(ee[:2] - obj[:2]))
        dz_ee_above_obj = float(ee[2] - obj[2])
        dist_3d = float(np.linalg.norm(ee[:3] - obj[:3]))
        lift_clearance = float(obj[2] - self.support_z)
        obj_disp = float(np.linalg.norm(obj[:2] - self._episode_obj_init_pos[:2]))
        dropped_off_surface = bool(obj[2] < self.support_z - DROP_BELOW_SUPPORT_M)

        holding_non_empty = bool(
            cmd_closed
            and GRASP_OPENING_MIN <= grip_open <= GRASP_OPENING_MAX
            and dist_3d <= GRASP_DIST_TOL_M
        )
        closed_empty = bool(cmd_closed and grip_open < GRASP_EMPTY_MAX)

        if name == "approach_above":
            entry = bool(grip_open >= OPEN_GRIPPER_MIN and not dropped_off_surface and dz_ee_above_obj >= 0.04)
            success = bool(
                xy_err <= APPROACH_XY_TOL_M
                and APPROACH_Z_MIN_M <= dz_ee_above_obj <= APPROACH_Z_MAX_M
                and grip_open >= OPEN_GRIPPER_MIN
                and obj_disp <= KNOCK_DISP_MAX_M
            )
            failure = bool(dropped_off_surface or obj_disp > 0.12)
            return StageSignals(entry=entry, success=success, failure=failure, reward=None)

        if name == "descend_and_grasp":
            entry = bool(
                xy_err <= APPROACH_XY_TOL_M
                and APPROACH_Z_MIN_M <= dz_ee_above_obj <= APPROACH_Z_MAX_M
                and grip_open >= OPEN_GRIPPER_MIN
                and not dropped_off_surface
            )
            success = bool(holding_non_empty and not dropped_off_surface)
            failure = bool(dropped_off_surface or closed_empty)
            return StageSignals(entry=entry, success=success, failure=failure, reward=None)

        if name == "lift_clear":
            entry = bool(holding_non_empty and not dropped_off_surface)
            success = bool(
                holding_non_empty
                and lift_clearance >= LIFT_CLEARANCE_MIN_M
                and not dropped_off_surface
            )
            failure = bool(dropped_off_surface or closed_empty or dist_3d > SLIP_DIST_MAX_M)
            return StageSignals(entry=entry, success=success, failure=failure, reward=None)

        raise ValueError(f"Unknown stage_name: {name}")

    def step(self, action: Any) -> tuple[Any, bool, bool]:
        import numpy as np

        act = np.asarray(action, dtype=np.float64).reshape(7)
        dpos = np.clip(act[:3], -MAX_POS_DELTA_M, MAX_POS_DELTA_M)
        drpy = np.clip(act[3:6], -MAX_ROT_DELTA_RAD, MAX_ROT_DELTA_RAD)
        grip_tgt = float(np.clip(act[6], 0.0, 1.0))

        cur_ee = self.get_eef_grasp_pose(self.active_arm)
        cur_rpy = _quat_wxyz_to_rpy(cur_ee[3:7]).astype(np.float64)
        tgt_pos = cur_ee[:3] + dpos
        tgt_rpy = np.array([_wrap_angle(cur_rpy[idx] + drpy[idx]) for idx in range(3)], dtype=np.float64)
        tgt_7d = np.concatenate([tgt_pos, _rpy_to_quat_wxyz(tgt_rpy)])

        cur_j = self.get_arm_joints(self.active_arm)
        sol_j = self.solve_grasp_pose_ik(self.active_arm, tgt_7d, cur_j)
        if sol_j is None:
            sol_j = cur_j
        else:
            sol_j = cur_j + np.clip(sol_j - cur_j, -0.12, 0.12)

        self.step_joints(sol_j, grip_tgt)
        self._steps += 1
        obs = self._measure_obs(add_noise=True)
        return obs, False, self._steps >= self.max_episode_steps

    def capture_head_rgb(self, path: Path) -> None:
        import numpy as np
        from PIL import Image
        from robodojo_x5.geometry import CAMERA_ALIASES

        # Flush render pipeline so freshly teleported poses appear cleanly in RGB.
        for _ in range(3):
            self.env.render()
        raw = self.env.get_obs_batch(env_idx_list=[self.slot], last_frame=True)[0]
        source = next((alias for alias in CAMERA_ALIASES["head"] if alias in raw["vision"]), None)
        if source is None:
            raise KeyError(f"Head camera missing from vision keys: {list(raw['vision'])}")
        arr = np.asarray(raw["vision"][source]["color"], dtype=np.uint8)[..., :3].copy()
        path.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(arr).save(path)

    def close(self) -> None:
        if getattr(self, "env", None) is not None:
            self.env.close()
            self.env = None
        if self._owns_app and getattr(self, "app", None) is not None:
            self.app.close()
            self.app = None


def make_environment(setting: Any, **kwargs: Any) -> RoboDojoGraspBinding:
    return RoboDojoGraspBinding(setting, **kwargs)

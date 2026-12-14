"""CPU validation for the optional Plane C MotionPlanner/cuRobo slot and OpenArm wholepath execution."""

from __future__ import annotations

import json
import math
from pathlib import Path
import socket
import tempfile
import threading
import time
import unittest

import uvicorn

from evoab.embody.openarm.curobo_config import (
    build_openarm_curobo_robot_cfg,
    capsule_to_spheres,
    export_openarm_curobo_templates,
    openarm_curobo_template_path,
)
from evoab.embody.openarm.dora_driver import OpenArmDoraConfig, OpenArmDoraDriver
from evoab.embody.openarm.hardware_server import (
    OpenArmHardwareConfig,
    build_openarm_hardware_adapter,
    load_hardware_config,
)
from evoab.embody.runtime import (
    ArmIKResult,
    ArmPlanResult,
    CuboidObstacle,
    CuRoboArmConfig,
    CuRoboConfig,
    CuRoboMotionPlanner,
    DispatchRefused,
    DriverPathCommand,
    PlannedPath,
    PlanningFailure,
    RobotEpisodeAdapter,
    Workspace,
)
from evoab.envs.prepared_episode import Episode
from evoab.envs.protocol.client import EnvironmentClient
from evoab.envs.protocol.contracts import (
    ArmCommand,
    EpisodeInfo,
    JointTarget,
    PathCommand,
    Pose,
    RequestRejected,
)
from evoab.envs.protocol.owner import OwnedAdapter
from evoab.envs.protocol.routes import build_router
from evoab.envs.protocol.service import EnvironmentService
from evoab.records.artifacts.store import ArtifactStore
from evoab.servers.hosting import create_app
from evoab.tools.gripper.provider import GripperTools


class _MockCuRoboArmBackend:
    """Deterministic single-arm backend emulating cuRobo FK, multi-seed IK, and MotionGen."""

    def __init__(
        self,
        side: str,
        *,
        obstacle_x_min: float | None = None,
        unreachable_x_min: float = 1.5,
        coarse_steps: int = 3,
        dt_s: float = 0.02,
    ) -> None:
        self.side = side
        self.base_y = 0.2 if side == "left" else -0.2
        self.obstacle_x_min = obstacle_x_min
        self.unreachable_x_min = unreachable_x_min
        self.coarse_steps = coarse_steps
        self.dt_s = dt_s
        self.plan_calls = 0
        self.ik_calls = 0
        self.closed = False

    def fk(self, joints: list[float]) -> Pose:
        return Pose(
            position=(0.3 + joints[0], self.base_y + joints[1], 0.4 + joints[2]),
            quaternion=(1.0, 0.0, 0.0, 0.0),
        )

    def solve_ik(self, seed_joints: list[float], target: Pose) -> ArmIKResult:
        self.ik_calls += 1
        if target.position[0] >= self.unreachable_x_min:
            return ArmIKResult(success=False, reason="ik_no_solution")
        if self.obstacle_x_min is not None and target.position[0] >= self.obstacle_x_min:
            return ArmIKResult(success=False, reason="obstacle_collision")
        sol = list(seed_joints)
        sol[0] = target.position[0] - 0.3
        sol[1] = target.position[1] - self.base_y
        sol[2] = target.position[2] - 0.4
        return ArmIKResult(success=True, joints=sol, position_error_m=0.0, rotation_error_rad=0.0)

    def plan_single(self, start_joints: list[float], target: Pose) -> ArmPlanResult:
        self.plan_calls += 1
        if target.position[0] >= self.unreachable_x_min:
            return ArmPlanResult(
                success=False,
                reason="ik_no_solution",
                message=f"Target unreachable for {self.side}",
                planning_time_s=0.002,
            )
        if self.obstacle_x_min is not None and target.position[0] >= self.obstacle_x_min:
            return ArmPlanResult(
                success=False,
                reason="obstacle_collision",
                message=f"World collision detected for {self.side}",
                planning_time_s=0.003,
            )
        goal = list(start_joints)
        goal[0] = target.position[0] - 0.3
        goal[1] = target.position[1] - self.base_y
        goal[2] = target.position[2] - 0.4
        traj = []
        for idx in range(1, self.coarse_steps + 1):
            alpha = idx / self.coarse_steps
            traj.append([a + (b - a) * alpha for a, b in zip(start_joints, goal)])
        return ArmPlanResult(success=True, trajectory=traj, dt_s=self.dt_s, planning_time_s=0.004)

    def close(self) -> None:
        self.closed = True


class _MockDoraFollower:
    """100 Hz simulated Dora follower writing arm status files and honoring agent_move.json."""

    def __init__(
        self,
        stage_dir: Path,
        *,
        sides: tuple[str, ...] = ("left", "right"),
        speed_rad_s: float = 4.0,
        fault_on_seq_offset: int | None = None,
        reject_on_seq_offset: int | None = None,
    ) -> None:
        self.stage_dir = stage_dir
        self.sides = sides
        self.speed_rad_s = speed_rad_s
        self.fault_on_seq_offset = fault_on_seq_offset
        self.reject_on_seq_offset = reject_on_seq_offset
        self.epoch = "mock-epoch-01"
        self.positions = {side: [0.0] * 7 + [-math.pi / 4] for side in sides}
        self.targets = {side: list(self.positions[side]) for side in sides}
        self.velocities = {side: [0.0] * 8 for side in sides}
        self.mode = {side: "holding" for side in sides}
        self.fault = {side: "" for side in sides}
        self.seen_seqs: list[int] = []
        self.hold_received = False
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        (self.stage_dir / "status").mkdir(parents=True, exist_ok=True)
        self._write_status()

    def _write_status(self) -> None:
        now = time.time()
        for side in self.sides:
            doc = {
                "updated_at": now,
                "control_epoch": self.epoch,
                "positions": list(self.positions[side]),
                "velocities": list(self.velocities[side]),
                "mode": self.mode[side],
                "powered": True,
                "fault": self.fault[side],
                "feedback_fresh": True,
                "bus": {"link_running": True, "healthy": True, "bus_off": 0, "error_passive": 0},
            }
            path = self.stage_dir / "status" / f"arm-{side}-status.json"
            tmp = path.with_suffix(".tmp")
            tmp.write_text(json.dumps(doc), encoding="utf-8")
            tmp.replace(path)

    def _step_once(self, dt: float) -> None:
        move_path = self.stage_dir / "agent_move.json"
        if move_path.is_file():
            try:
                doc = json.loads(move_path.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                doc = None
            if isinstance(doc, dict) and doc.get("seq") not in self.seen_seqs:
                seq = int(doc["seq"])
                self.seen_seqs.append(seq)
                offset = len(self.seen_seqs)
                if doc.get("mode") == "hold":
                    self.hold_received = True
                    for side in self.sides:
                        self.targets[side] = list(self.positions[side])
                        self.mode[side] = "holding"
                elif self.reject_on_seq_offset is not None and offset == self.reject_on_seq_offset:
                    receipt = {
                        "seq": seq,
                        "accepted": False,
                        "dispatched": offset > 1,
                        "stop_confirmed": True,
                        "error": "operator rejected waypoint",
                    }
                    (self.stage_dir / "agent_move_receipt.json").write_text(json.dumps(receipt), encoding="utf-8")
                else:
                    if self.fault_on_seq_offset is not None and offset == self.fault_on_seq_offset:
                        self.fault[self.sides[0]] = "overcurrent"
                    raw_targets = doc.get("targets") or {}
                    for side in self.sides:
                        if side in raw_targets:
                            self.targets[side] = [float(v) for v in raw_targets[side]]
                            self.mode[side] = "following"

        max_delta = self.speed_rad_s * dt
        for side in self.sides:
            moved = False
            for idx in range(8):
                diff = self.targets[side][idx] - self.positions[side][idx]
                if abs(diff) <= max_delta:
                    self.velocities[side][idx] = diff / dt if dt > 0 else 0.0
                    self.positions[side][idx] = self.targets[side][idx]
                else:
                    step = math.copysign(max_delta, diff)
                    self.positions[side][idx] += step
                    self.velocities[side][idx] = step / dt
                    moved = True
            if not moved and self.mode[side] == "following":
                self.mode[side] = "holding"
                self.velocities[side] = [0.0] * 8
        self._write_status()

    def start(self) -> None:
        def _loop():
            while not self._stop.is_set():
                self._step_once(0.01)
                time.sleep(0.01)

        self._thread = threading.Thread(target=_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)


def _start_http_service(adapter: RobotEpisodeAdapter, artifact_root: Path):
    owner = OwnedAdapter(lambda: adapter)
    info = EpisodeInfo(
        episode_id=adapter.episode_id,
        task=adapter.instruction,
        integration="openarm",
        environment=owner.description,
        capabilities=["pose", "published_observations"],
    )
    service = EnvironmentService(owner, info, ArtifactStore(artifact_root))
    service.initialize()
    app = create_app(build_router(service))
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    config = uvicorn.Config(app, host="127.0.0.1", port=port, log_level="error")
    server = uvicorn.Server(config)
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()
    deadline = time.monotonic() + 5.0
    while not server.started and time.monotonic() < deadline:
        time.sleep(0.02)

    def _stop():
        server.should_exit = True
        thread.join(timeout=5.0)
        service.close()
        owner.close()

    return f"http://127.0.0.1:{port}", _stop


class CuRoboMotionPlannerTests(unittest.TestCase):
    def test_config_loads_and_resolves_paths_without_curobo_installed(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            toml_path = root / "openarm_curobo.toml"
            toml_path.write_text(
                """
[arms]
stage_dir = "stage"
sides = ["left", "right"]
motion_execution = "wholepath"

[planner]
device = "cuda:0"
num_ik_seeds = 32
interpolation_dt = 0.04
table_height_z = 0.02

[planner.arms.left]
robot_config_path = "curobo/openarm_left.yml"
urdf_path = "urdf/openarm.urdf"

[planner.arms.right]
robot_config_path = "curobo/openarm_right.yml"

[[planner.cuboids]]
name = "mast"
dims = [0.1, 0.1, 0.6]
pose = [0.0, 0.0, 0.3, 1.0, 0.0, 0.0, 0.0]
""".strip(),
                encoding="utf-8",
            )
            cfg = load_hardware_config(toml_path)
            self.assertEqual(cfg.arms.motion_execution, "wholepath")
            self.assertIsNotNone(cfg.planner)
            assert cfg.planner is not None
            self.assertEqual(cfg.planner.arms["left"].robot_config_path, (root / "curobo/openarm_left.yml").resolve())
            self.assertEqual(cfg.planner.arms["left"].urdf_path, (root / "urdf/openarm.urdf").resolve())
            world = cfg.planner.build_world_dict()
            self.assertIn("evoab_table", world["cuboid"])
            self.assertIn("mast", world["cuboid"])
            self.assertAlmostEqual(world["cuboid"]["evoab_table"]["pose"][2], 0.02 - 0.025)

    def test_curobo_planner_subdivides_and_synchronizes_dual_arm_trajectories(self):
        cfg = CuRoboConfig(
            arms={
                "left": CuRoboArmConfig(robot_config_path=Path("left.yml")),
                "right": CuRoboArmConfig(robot_config_path=Path("right.yml")),
            },
        )
        backends: dict[str, _MockCuRoboArmBackend] = {}

        def _factory(side, arm_cfg, planner_cfg):
            backend = _MockCuRoboArmBackend(side, coarse_steps=2, dt_s=0.02)
            backends[side] = backend
            return backend

        planner = CuRoboMotionPlanner(cfg, backend_factory=_factory)
        current = {"left": [0.0] * 7, "right": [0.0] * 7}
        # 0.24 rad jump with max_joint_step_rad=0.08 must be subdivided into >= 3 segments.
        plan = planner.plan_path(
            current,
            {"left": Pose(position=(0.54, 0.2, 0.4), quaternion=(1.0, 0.0, 0.0, 0.0))},
            held_joints={"right": [0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]},
            max_joint_step_rad=0.08,
        )
        self.assertIsInstance(plan, PlannedPath)
        assert isinstance(plan, PlannedPath)
        self.assertGreaterEqual(len(plan.waypoints), 4)
        prev = current["left"]
        for wp in plan.waypoints:
            self.assertEqual(wp["right"], [0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            self.assertTrue(all(abs(a - b) <= 0.08 + 1e-6 for a, b in zip(wp["left"], prev)))
            prev = wp["left"]
        self.assertAlmostEqual(plan.waypoints[-1]["left"][0], 0.24, places=5)
        self.assertEqual(backends["left"].plan_calls, 1)
        self.assertEqual(backends["right"].plan_calls, 0)
        planner.close()
        self.assertTrue(all(b.closed for b in backends.values()))

    def test_wholepath_single_goal_move_and_set_gripper_over_http_v4(self):
        with tempfile.TemporaryDirectory() as tmp:
            stage_dir = Path(tmp) / "stage"
            follower = _MockDoraFollower(stage_dir, speed_rad_s=6.0)
            follower.start()
            try:
                curobo_cfg = CuRoboConfig(
                    arms={
                        "left": CuRoboArmConfig(robot_config_path=Path("left.yml")),
                        "right": CuRoboArmConfig(robot_config_path=Path("right.yml")),
                    },
                    interpolation_dt=0.02,
                )
                planner = CuRoboMotionPlanner(
                    curobo_cfg,
                    backend_factory=lambda side, _a, _c: _MockCuRoboArmBackend(
                        side, obstacle_x_min=0.75, coarse_steps=3, dt_s=0.015,
                    ),
                )
                hw_cfg = OpenArmHardwareConfig(
                    arms=OpenArmDoraConfig(
                        stage_dir=stage_dir,
                        motion_execution="wholepath",
                        control_period_s=0.05,
                        path_waypoint_period_s=0.015,
                        settle_timeout_s=1.0,
                        poll_interval_s=0.005,
                        settle_joint_tolerance_rad=0.005,
                        max_joint_step_rad=0.08,
                        max_gripper_step_rad=0.25,
                        workspace={
                            "left": Workspace(lower_m=(-0.5, -0.5, -0.5), upper_m=(1.0, 1.0, 1.0)),
                            "right": Workspace(lower_m=(-0.5, -0.5, -0.5), upper_m=(1.0, 1.0, 1.0)),
                        },
                    ),
                )
                adapter = build_openarm_hardware_adapter(
                    hw_cfg,
                    episode_id="ep_curobo_wp",
                    task="openarm_wholepath",
                    instruction="Move left arm and close gripper.",
                    allow_motion=True,
                    planner=planner,
                )
                self.assertEqual(adapter.description.metadata["motion_execution"], "wholepath")
                url, stop_http = _start_http_service(adapter, Path(tmp) / "service_artifacts")
                try:
                    client = EnvironmentClient(url)
                    connected = client.connect()
                    store = ArtifactStore(Path(tmp) / "artifacts")
                    episode = Episode(client, connected, Path(tmp) / "run", artifacts=store)
                    tools = GripperTools(episode)

                    # 1. Single-goal move over 0.20 m with max_steps=60 (verifies PathCommand max_segments=60).
                    move_out = tools.move(
                        targets=[{"arm": "left", "pose": [0.50, 0.20, 0.40, 0.0, 0.0, 0.0]}],
                        max_steps=60,
                    )
                    self.assertTrue(move_out.success, move_out.to_dict())
                    move_fb = move_out.extra["feedback"]
                    self.assertEqual(move_fb["execution"], "wholepath")
                    self.assertTrue(move_fb["pose_reached"])
                    self.assertEqual(move_fb["stop_reason"], "pose_reached")
                    self.assertAlmostEqual(episode.state.arms["left"].control_pose.position[0], 0.50, places=2)
                    self.assertAlmostEqual(episode.state.arms["right"].control_pose.position[0], 0.30, places=3)

                    # 2. Stationary set_gripper full close (1.0 -> 0.0 = 0.785 rad > 0.25 max_gripper_step_rad)
                    # must bypass MotionGen and ramp smoothly within max_gripper_step_rad.
                    grip_out = tools.set_gripper(targets=[{"arm": "left", "gripper": 0.0}], max_steps=2)
                    self.assertTrue(grip_out.success, grip_out.to_dict())
                    grip_fb = grip_out.extra["feedback"]
                    self.assertEqual(grip_fb["execution"], "wholepath_joint_hold")
                    self.assertTrue(grip_fb["arms"]["left"]["opening_reached"])
                    self.assertLessEqual(abs(episode.state.arms["left"].gripper - 0.0), 0.05)

                    # 3. Collision target is rejected before dispatch without advancing state_version.
                    version_before = episode.state.state_version
                    seqs_before = len(follower.seen_seqs)
                    blocked_out = tools.move(
                        targets=[{"arm": "left", "pose": [0.80, 0.20, 0.40, 0.0, 0.0, 0.0]}],
                    )
                    blocked_fb = blocked_out.extra["feedback"]
                    self.assertFalse(blocked_fb["pose_reached"])
                    self.assertTrue(blocked_fb["no_execution"])
                    self.assertEqual(episode.state.state_version, version_before)
                    self.assertEqual(len(follower.seen_seqs), seqs_before)
                finally:
                    stop_http()
            finally:
                follower.stop()

    def test_execute_path_mid_trajectory_fault_holds_and_latches_recovery(self):
        with tempfile.TemporaryDirectory() as tmp:
            stage_dir = Path(tmp) / "stage"
            follower = _MockDoraFollower(stage_dir, speed_rad_s=5.0, fault_on_seq_offset=2)
            follower.start()
            try:
                curobo_cfg = CuRoboConfig(
                    arms={
                        "left": CuRoboArmConfig(robot_config_path=Path("left.yml")),
                        "right": CuRoboArmConfig(robot_config_path=Path("right.yml")),
                    },
                    interpolation_dt=0.02,
                )
                planner = CuRoboMotionPlanner(
                    curobo_cfg,
                    backend_factory=lambda side, _a, _c: _MockCuRoboArmBackend(side, coarse_steps=4, dt_s=0.02),
                )
                hw_cfg = OpenArmHardwareConfig(
                    arms=OpenArmDoraConfig(
                        stage_dir=stage_dir,
                        motion_execution="wholepath",
                        control_period_s=0.05,
                        path_waypoint_period_s=0.02,
                        settle_timeout_s=0.5,
                        poll_interval_s=0.005,
                        max_joint_step_rad=0.08,
                    ),
                )
                adapter = build_openarm_hardware_adapter(
                    hw_cfg,
                    episode_id="ep_fault",
                    task="openarm_fault",
                    instruction="Fault mid-path.",
                    allow_motion=True,
                    planner=planner,
                )
                receipt = adapter.step_path(
                    PathCommand(
                        arms={
                            "left": ArmCommand(
                                pose=Pose(position=(0.54, 0.20, 0.40), quaternion=(1.0, 0.0, 0.0, 0.0)),
                                gripper=1.0,
                            ),
                            "right": JointTarget(joints=[0.0] * 7, gripper=1.0),
                        },
                        max_segments=10,
                        segment_m=0.025,
                    )
                )
                self.assertFalse(receipt.accepted)
                self.assertEqual(receipt.execution_outcome, "partial")
                self.assertTrue(receipt.requires_operator_recovery)
                self.assertIsNotNone(adapter.fault)
                move_doc = json.loads((stage_dir / "agent_move.json").read_text(encoding="utf-8"))
                self.assertEqual(move_doc.get("mode"), "hold")
                deadline = time.monotonic() + 0.5
                while not follower.hold_received and time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertTrue(follower.hold_received)
                # Once fault-latched, subsequent motion is refused.
                with self.assertRaises(RequestRejected):
                    adapter.step_path(
                        PathCommand(
                            arms={
                                "left": JointTarget(joints=[0.0] * 7, gripper=1.0),
                                "right": JointTarget(joints=[0.0] * 7, gripper=1.0),
                            },
                            max_segments=1,
                            segment_m=0.025,
                        )
                    )
                adapter.close()
            finally:
                follower.stop()

    def test_stepwise_openarm_unchanged_without_planner(self):
        with tempfile.TemporaryDirectory() as tmp:
            stage_dir = Path(tmp) / "stage"
            follower = _MockDoraFollower(stage_dir)
            follower.start()
            try:
                hw_cfg = OpenArmHardwareConfig(
                    arms=OpenArmDoraConfig(stage_dir=stage_dir),
                )
                driver = OpenArmDoraDriver(hw_cfg.arms)
                topology = driver.describe()
                self.assertEqual(topology.motion_execution, "stepwise")
                # Without motion_execution="wholepath", RobotEpisodeAdapter does not expose step_path.
                curobo_cfg = CuRoboConfig(
                    arms={
                        "left": CuRoboArmConfig(robot_config_path=Path("left.yml")),
                        "right": CuRoboArmConfig(robot_config_path=Path("right.yml")),
                    },
                )
                kin = CuRoboMotionPlanner(
                    curobo_cfg,
                    backend_factory=lambda side, _a, _c: _MockCuRoboArmBackend(side),
                )
                adapter = build_openarm_hardware_adapter(
                    hw_cfg,
                    episode_id="ep_stepwise",
                    task="openarm_stepwise",
                    instruction="Stepwise default unchanged.",
                    allow_motion=True,
                    kinematics=kin,
                )
                self.assertNotIn("motion_execution", adapter.description.metadata)
                self.assertFalse(hasattr(adapter, "step_path"))
                adapter.close()
            finally:
                follower.stop()

    def test_stepwise_tier_a_uses_curobo_kinematics_and_feasibility_check(self):
        curobo_cfg = CuRoboConfig(
            arms={
                "left": CuRoboArmConfig(robot_config_path=Path("left.yml")),
                "right": CuRoboArmConfig(robot_config_path=Path("right.yml")),
            },
        )
        planner = CuRoboMotionPlanner(
            curobo_cfg,
            backend_factory=lambda side, _a, _c: _MockCuRoboArmBackend(side, obstacle_x_min=0.70),
        )
        current = {"left": [0.0] * 7, "right": [0.0] * 7}
        poses = planner.fk(current)
        self.assertAlmostEqual(poses["left"].position[0], 0.30)
        solved = planner.solve_step(
            current,
            {"left": Pose(position=(0.35, 0.20, 0.40), quaternion=(1.0, 0.0, 0.0, 0.0))},
        )
        self.assertAlmostEqual(solved["left"][0], 0.05)
        self.assertIsNone(
            planner.check_joint_pose_path(
                current,
                [
                    {
                        "left": Pose(position=(0.45, 0.20, 0.40), quaternion=(1.0, 0.0, 0.0, 0.0)),
                        "right": poses["right"],
                    }
                ],
            )
        )
        failure = planner.check_joint_pose_path(
            current,
            [
                {
                    "left": Pose(position=(0.75, 0.20, 0.40), quaternion=(1.0, 0.0, 0.0, 0.0)),
                    "right": poses["right"],
                }
            ],
        )
        self.assertIsNotNone(failure)
        assert failure is not None
        self.assertEqual(failure.arm, "left")
        self.assertEqual(failure.reason, "obstacle_collision")

    def test_openarm_curobo_templates_match_capsule_geometry(self):
        import yaml

        for side in ("left", "right"):
            template_path = openarm_curobo_template_path(side)
            self.assertTrue(template_path.is_file(), f"Missing template {template_path}")
            loaded = yaml.safe_load(template_path.read_text(encoding="utf-8"))
            generated = build_openarm_curobo_robot_cfg(side)
            self.assertEqual(loaded, generated)
            kin = loaded["robot_cfg"]["kinematics"]
            self.assertEqual(kin["base_link"], f"openarm_{side}_base_link")
            self.assertEqual(kin["tool_frames"], [f"openarm_{side}_ee_base_link"])
            self.assertEqual(len(kin["cspace"]["joint_names"]), 7)
            self.assertEqual(len(kin["collision_link_names"]), 8)
            for link in kin["collision_link_names"]:
                spheres = kin["collision_spheres"][link]
                self.assertGreaterEqual(len(spheres), 1)
                for sphere in spheres:
                    self.assertEqual(len(sphere["center"]), 3)
                    self.assertGreater(sphere["radius"], 0.0)
            self.assertIn(f"openarm_{side}_link2", kin["self_collision_ignore"][f"openarm_{side}_base_link"])

        left_cfg = build_openarm_curobo_robot_cfg("left")["robot_cfg"]["kinematics"]
        right_cfg = build_openarm_curobo_robot_cfg("right")["robot_cfg"]["kinematics"]
        # Mirrored base_link sphere Y coordinates must be opposite in sign.
        left_y = left_cfg["collision_spheres"]["openarm_left_base_link"][0]["center"][1]
        right_y = right_cfg["collision_spheres"]["openarm_right_base_link"][0]["center"][1]
        self.assertAlmostEqual(left_y, -right_y, places=6)

        with tempfile.TemporaryDirectory() as tmp:
            written = export_openarm_curobo_templates(Path(tmp), urdf_path="custom/openarm.urdf")
            self.assertEqual(set(written), {"left", "right"})
            exported = yaml.safe_load(written["left"].read_text(encoding="utf-8"))
            self.assertEqual(exported["robot_cfg"]["kinematics"]["urdf_path"], "custom/openarm.urdf")

    def test_wholepath_stationary_reports_stalled_and_executed_steps(self):
        from evoab.envs.protocol.contracts import (
            ArmControlCapabilities,
            ArmDescription,
            ArmState,
            EnvironmentDescription,
            EnvironmentState,
            PathCommand,
            StepReceipt,
        )
        from evoab.tools.gripper.contracts import StationaryRequest
        from evoab.tools.gripper.motion import MotionExecutor

        opening_model = {
            "command_offset_m": 0.0,
            "command_scale_m": 0.0888,
            "min_opening_m": 0.0,
            "max_opening_m": 0.0888,
        }

        class _WholepathStallBackend:
            def __init__(self):
                self.description = EnvironmentDescription(
                    arms=[
                        ArmDescription(
                            name="right",
                            control_frame="grasp_site",
                            grasp_site_description="finger midpoint",
                            rotation_radius_m=0.1,
                            joint_names=[f"j{i}" for i in range(6)],
                            control=ArmControlCapabilities(commands=["joints", "pose"]),
                        )
                    ],
                    cameras=[],
                    control_frequency_hz=25,
                    max_episode_steps=100,
                    metadata={
                        "motion_execution": "wholepath",
                        "motion_parameters": {"max_step_m": 0.02},
                        "gripper_opening_models": {"right": opening_model},
                    },
                )
                self._state = EnvironmentState(
                    arms={
                        "right": ArmState(
                            control_pose=Pose(position=(0.2, -0.2, 0.8), quaternion=(1.0, 0.0, 0.0, 0.0)),
                            joints=[0.0] * 6,
                            gripper=0.65,
                            gripper_command=0.65,
                            metadata={"gripper_opening_m": 0.058},
                        )
                    },
                    state_version=0,
                    native_steps=0,
                )

            def read_state(self):
                return self._state

            def step_path(self, command: PathCommand) -> StepReceipt:
                self._state = EnvironmentState(
                    arms={
                        "right": ArmState(
                            control_pose=self._state.arms["right"].control_pose,
                            joints=[0.0] * 6,
                            gripper=0.48,
                            gripper_command=0.0,
                            metadata={"gripper_opening_m": 0.043},
                        )
                    },
                    state_version=1,
                    native_steps=8,
                )
                return StepReceipt(
                    accepted=True,
                    state=self._state,
                    diagnostics={"opening_statuses": {"right": "stalled"}, "steps": 8},
                    stop_confirmed=True,
                )

        executor = MotionExecutor(_WholepathStallBackend())
        fb = executor.stationary(
            StationaryRequest(arms=["right"], grippers={"right": 0.0}, max_steps=24, closing_arms={"right"})
        )
        self.assertEqual(fb["execution"], "wholepath_joint_hold")
        self.assertEqual(fb["stop_reason"], "opening_stalled")
        self.assertEqual(fb["steps_executed"], 8)
        self.assertEqual(fb["executed_native_steps"], 8)
        self.assertEqual(fb["arms"]["right"]["opening_status"], "stalled")
        self.assertFalse(fb["arms"]["right"]["opening_reached"])

    def test_missing_curobo_raises_clear_runtime_error_at_instantiation(self):
        import sys
        from unittest.mock import patch

        cfg = CuRoboConfig(
            arms={"left": CuRoboArmConfig(robot_config_path=Path("left.yml"))},
        )
        unified_cfg = CuRoboConfig(
            robot_config_path=Path("unified.yml"),
            arms={"main": CuRoboArmConfig()},
        )
        with patch.dict(sys.modules, {"curobo": None, "curobo.config_io": None}):
            for item in (cfg, unified_cfg):
                with self.assertRaises(RuntimeError) as ctx:
                    CuRoboMotionPlanner(item)
                self.assertIn("cuRobo", str(ctx.exception))

    def test_r1_lite_curobo_templates_and_hardware_wholepath_over_http_v4(self):
        import yaml

        from evoab.embody.r1_lite.adapter import R1LiteHardware
        from evoab.embody.r1_lite.adapter import load_hardware_config as load_r1_config
        from evoab.embody.r1_lite.curobo_config import (
            build_r1_lite_curobo_robot_cfg,
            build_r1_lite_stock_curobo_config,
            export_r1_lite_curobo_templates,
            r1_lite_curobo_template_path,
        )

        for side in ("left", "right"):
            template_path = r1_lite_curobo_template_path(side)
            self.assertTrue(template_path.is_file(), f"Missing R1 Lite template {template_path}")
            loaded = yaml.safe_load(template_path.read_text(encoding="utf-8"))
            generated = build_r1_lite_curobo_robot_cfg(side)
            self.assertEqual(loaded, generated)
            kin = loaded["robot_cfg"]["kinematics"]
            self.assertEqual(kin["base_link"], "base_link")
            self.assertEqual(kin["tool_frames"], [f"{side}_gripper_link"])
            self.assertEqual(len(kin["cspace"]["joint_names"]), 6)
            self.assertEqual(len(kin["collision_link_names"]), 8)
            self.assertEqual(kin["lock_joints"], {"torso_joint1": 0.0, "torso_joint2": 0.0, "torso_joint3": 0.0})
            self.assertIn(f"{side}_arm_link6", kin["self_collision_ignore"][f"{side}_arm_link4"])

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            written = export_r1_lite_curobo_templates(root / "out", urdf_path="custom/r1.urdf")
            self.assertEqual(set(written), {"left", "right"})
            stock_cfg = build_r1_lite_stock_curobo_config(root / "robot.urdf", grasp_offset_x=0.056)
            self.assertEqual(len(stock_cfg.cuboids), 1)
            assert stock_cfg.arms["left"].tool_pose_offset is not None
            self.assertAlmostEqual(stock_cfg.arms["left"].tool_pose_offset.position[0], 0.056)

            toml_path = root / "r1_lite_curobo.toml"
            toml_path.write_text(
                """
sdk_version = "2026.1"
frame_id = "base_link"
motion_execution = "wholepath"
path_waypoint_period_s = 0.02

[planner]
device = "cuda:0"
table_height_z = 0.79

[planner.arms.left]
robot_config_path = "curobo/r1_lite_left.yml"
urdf_path = "urdf/r1_lite.urdf"

[planner.arms.right]
robot_config_path = "curobo/r1_lite_right.yml"
""".strip(),
                encoding="utf-8",
            )
            r1_cfg = load_r1_config(toml_path)
            self.assertEqual(r1_cfg.motion_execution, "wholepath")
            assert r1_cfg.planner is not None
            self.assertEqual(r1_cfg.planner.arms["left"].urdf_path, (root / "urdf/r1_lite.urdf").resolve())

            planner = CuRoboMotionPlanner(
                r1_cfg.planner,
                backend_factory=lambda side, _a, _c: _MockCuRoboArmBackend(
                    side, obstacle_x_min=0.75, coarse_steps=3, dt_s=0.02,
                ),
            )

            class _MockR1SdkTransport:
                def __init__(self, kin_planner: CuRoboMotionPlanner) -> None:
                    self.kin = kin_planner
                    self.joints = {"left": [0.0] * 6, "right": [0.0] * 6}
                    self.poses = self.kin.fk(self.joints)
                    self.gripper_mm = {"left": 100.0, "right": 100.0}
                    self.step_paths: list[list[dict]] = []
                    self.closed = False

                def _snapshot(self) -> dict:
                    return {
                        "captured_at": time.time(),
                        "arms": {
                            side: {
                                "pose": self.poses[side].model_dump(mode="json"),
                                "frame_id": "base_link",
                                "joints": list(self.joints[side]),
                                "gripper_mm": self.gripper_mm[side],
                            }
                            for side in ("left", "right")
                        },
                        "images": {},
                    }

                def request(self, operation: str, **payload) -> dict:
                    if operation == "read":
                        return self._snapshot()
                    if operation == "read_cameras":
                        return {"captured_at": time.time(), "images": {}}
                    if operation == "step_path":
                        waypoints = payload["waypoints"]
                        self.step_paths.append(waypoints)
                        last_targets = waypoints[-1]["targets"]
                        for side, item in last_targets.items():
                            p = Pose.model_validate(item["pose"])
                            self.poses[side] = p
                            self.joints[side][0] = p.position[0] - 0.3
                            self.joints[side][1] = p.position[1] - (0.2 if side == "left" else -0.2)
                            self.joints[side][2] = p.position[2] - 0.4
                            if item["send_gripper"]:
                                self.gripper_mm[side] = 100.0 * float(item["gripper"])
                        return self._snapshot()
                    raise AssertionError(f"Unexpected operation {operation}")

                def close(self) -> None:
                    self.closed = True

            transport = _MockR1SdkTransport(planner)
            cam_transport = _MockR1SdkTransport(planner)
            # Omit cameras in test config so HTTP observation checks run without JPEG fixtures.
            adapter = R1LiteHardware(
                transport,
                r1_cfg,
                episode_id="ep_r1_wp",
                task="r1_wholepath",
                instruction="Move R1 Lite arm with cuRobo wholepath.",
                camera_transport=cam_transport,
                allow_motion=True,
                planner=planner,
            )
            adapter.description.cameras.clear()
            url, stop_http = _start_http_service(adapter, root / "service_artifacts")
            try:
                client = EnvironmentClient(url)
                connected = client.connect()
                episode = Episode(client, connected, root / "run", artifacts=ArtifactStore(root / "artifacts"))
                tools = GripperTools(episode)

                feas = tools.check_move_feasibility(
                    targets=[{"arm": "left", "pose": [0.48, 0.20, 0.40, 0.0, 0.0, 0.0]}],
                )
                self.assertTrue(feas.extra["kinematically_feasible"], feas.to_dict())

                move_out = tools.move(
                    targets=[{"arm": "left", "pose": [0.48, 0.20, 0.40, 0.0, 0.0, 0.0]}],
                    max_steps=30,
                )
                self.assertTrue(move_out.success, move_out.to_dict())
                self.assertEqual(move_out.extra["feedback"]["execution"], "wholepath")
                self.assertTrue(move_out.extra["feedback"]["pose_reached"])
                self.assertGreaterEqual(len(transport.step_paths[-1]), 3)
                # Every intermediate pose-native waypoint must carry a resolved Cartesian pose.
                for wp in transport.step_paths[-1]:
                    self.assertIn("pose", wp["targets"]["left"])
                    self.assertIn("pose", wp["targets"]["right"])

                grip_out = tools.set_gripper(targets=[{"arm": "left", "gripper": "close"}])
                self.assertTrue(grip_out.success, grip_out.to_dict())
                self.assertEqual(grip_out.extra["feedback"]["execution"], "wholepath_joint_hold")
                self.assertAlmostEqual(episode.state.arms["left"].gripper, 0.0, places=3)

                paths_before = len(transport.step_paths)
                version_before = episode.state.state_version
                blocked = tools.move(
                    targets=[{"arm": "left", "pose": [0.80, 0.20, 0.40, 0.0, 0.0, 0.0]}],
                )
                self.assertTrue(blocked.extra["feedback"]["no_execution"])
                self.assertEqual(len(transport.step_paths), paths_before)
                self.assertEqual(episode.state.state_version, version_before)
            finally:
                stop_http()

    def test_zerith_h1_curobo_templates_and_mobile_base_offset_planning(self):
        import os
        import yaml

        from evoab.embody.zerith_h1.curobo_config import (
            build_zerith_h1_curobo_config,
            build_zerith_h1_curobo_robot_cfg,
            export_zerith_h1_curobo_templates,
            zerith_h1_curobo_template_path,
        )

        for side in ("left", "right"):
            template_path = zerith_h1_curobo_template_path(side)
            self.assertTrue(template_path.is_file(), f"Missing Zerith H1 template {template_path}")
            loaded = yaml.safe_load(template_path.read_text(encoding="utf-8"))
            generated = build_zerith_h1_curobo_robot_cfg(side)
            self.assertEqual(loaded, generated)
            kin = loaded["robot_cfg"]["kinematics"]
            self.assertEqual(kin["base_link"], "body_yaw_link")
            self.assertEqual(kin["tool_frames"], [f"{side}_wrist_pitch_link"])
            self.assertEqual(len(kin["cspace"]["joint_names"]), 7)
            self.assertIn("body_yaw_link", kin["collision_link_names"])
            self.assertIn(f"{side}_wrist_pitch_link", kin["collision_link_names"])

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            written = export_zerith_h1_curobo_templates(root / "out", urdf_path="custom/h1.urdf")
            self.assertEqual(set(written), {"left", "right"})
            cfg = build_zerith_h1_curobo_config(root / "Zerith_H1_PRO.urdf")

            seen_worlds: dict[str, list[CuboidObstacle]] = {}

            class _OffsetAwareMockBackend(_MockCuRoboArmBackend):
                def update_world(self, obstacles):
                    seen_worlds[self.side] = list(obstacles)

            planner = CuRoboMotionPlanner(
                cfg,
                backend_factory=lambda side, _a, _c: _OffsetAwareMockBackend(side, coarse_steps=2),
            )
            # 90 deg yaw rotation of body_yaw_link at (1.0, 2.0, 0.8): w=cos(pi/4), z=sin(pi/4).
            half_s2 = math.sqrt(0.5)
            body_yaw = Pose(position=(1.0, 2.0, 0.8), quaternion=(half_s2, 0.0, 0.0, half_s2))
            planner.update_world(
                [CuboidObstacle(name="table", dims=(0.4, 0.96, 0.05), pose=(1.0, 3.0, 0.8, 1.0, 0.0, 0.0, 0.0))],
                base_pose=body_yaw,
            )
            # World point (1.0, 3.0, 0.8) lies at +1.0 m along local +X of a +90-deg yawed base at (1.0, 2.0, 0.8).
            self.assertAlmostEqual(seen_worlds["left"][0].pose[0], 1.0, places=5)
            self.assertAlmostEqual(seen_worlds["left"][0].pose[1], 0.0, places=5)

            zeros = {"left": [0.0] * 7, "right": [0.0] * 7}
            fk_world = planner.fk(zeros, base_pose=body_yaw)
            # Local ee=(0.3, 0.2, 0.4) + tool_offset=(0.181, 0, 0) => local grasp=(0.481, 0.2, 0.4).
            # Rotated +90 deg around Z => (-0.2, 0.481, 0.4) + (1.0, 2.0, 0.8) = (0.8, 2.481, 1.2).
            self.assertAlmostEqual(fk_world["left"].position[0], 0.8, places=5)
            self.assertAlmostEqual(fk_world["left"].position[1], 2.481, places=5)
            self.assertAlmostEqual(fk_world["left"].position[2], 1.2, places=5)
            solved = planner.solve_step(zeros, {"left": fk_world["left"]}, base_pose=body_yaw)
            self.assertTrue(all(abs(v) < 1e-5 for v in solved["left"]), solved)

            native_root = os.environ.get("H1_NATIVE_ROOT")
            if native_root and Path(native_root).is_dir():
                import xml.etree.ElementTree as ET
                from evoab.embody.runtime.curobo_planner import _sanitize_urdf_for_curobo
                from evoab.embody.zerith_h1.adapter import ZerithH1
                from evoab.envs.protocol.contracts import TorsoCommand

                src_urdf = Path(native_root) / "assets" / "urdf" / "Zerith_H1_PRO.urdf"
                patched_urdf, tmp_urdf = _sanitize_urdf_for_curobo(src_urdf)
                try:
                    self.assertIsNotNone(tmp_urdf)
                    self.assertNotEqual(patched_urdf, src_urdf)
                    patched_root = ET.parse(patched_urdf).getroot()
                    lw_vel = float(
                        patched_root.find(".//joint[@name='left_wrist_roll_joint']/limit").attrib["velocity"]
                    )
                    self.assertAlmostEqual(lw_vel, 16.747, places=3)
                finally:
                    if tmp_urdf is not None:
                        tmp_urdf.unlink(missing_ok=True)

                # Build a mock backend whose FK/IK aligns with live MuJoCo grasp sites in body_yaw_link frame.
                probe_h1 = ZerithH1(Path(native_root), "h1_probe", 50)
                home_joints = {s: list(probe_h1.read_state().arms[s].joints) for s in ("left", "right")}
                home_world = {s: probe_h1.read_state().arms[s].control_pose for s in ("left", "right")}
                by_pose = probe_h1._body_yaw_world_pose()
                probe_h1.close()

                from evoab.embody.runtime import pose_compose, pose_inverse

                inv_offset = pose_inverse(Pose(position=(0.181, 0.0, 0.0), quaternion=(1.0, 0.0, 0.0, 0.0)))
                home_ee_local = {
                    s: pose_compose(pose_compose(pose_inverse(by_pose), home_world[s]), inv_offset)
                    for s in ("left", "right")
                }

                class _H1StationaryMockBackend:
                    def __init__(self, side: str) -> None:
                        self.side = side
                        self.world_updates = 0

                    def update_world(self, obstacles):
                        self.world_updates += 1

                    def fk(self, joints: list[float]) -> Pose:
                        return home_ee_local[self.side]

                    def solve_ik(self, seed_joints: list[float], target: Pose) -> ArmIKResult:
                        return ArmIKResult(success=True, joints=list(home_joints[self.side]), position_error_m=0.0, rotation_error_rad=0.0)

                    def plan_single(self, start_joints: list[float], target: Pose) -> ArmPlanResult:
                        return ArmPlanResult(success=True, trajectory=[list(home_joints[self.side])], dt_s=0.04)

                    def close(self) -> None:
                        pass

                h1_backends: dict[str, _H1StationaryMockBackend] = {}
                h1_planner = CuRoboMotionPlanner(
                    cfg,
                    backend_factory=lambda s, _a, _c: h1_backends.setdefault(s, _H1StationaryMockBackend(s)),
                )
                h1 = ZerithH1(Path(native_root), "h1_curobo", 50, curobo_planner=h1_planner)
                try:
                    self.assertEqual(h1.description.metadata.get("motion_execution"), "wholepath")
                    # Lift torso by +4 cm and verify step_path re-syncs dynamic world obstacles and succeeds.
                    torso_receipt = h1.step_body(TorsoCommand(lift_m=0.40))
                    self.assertTrue(torso_receipt.accepted)
                    state_now = h1.read_state()
                    arm_receipt = h1.step_path(
                        PathCommand(
                            arms={
                                "left": ArmCommand(pose=state_now.arms["left"].control_pose, gripper=1.0),
                                "right": JointTarget(joints=state_now.arms["right"].joints, gripper=1.0),
                            },
                            max_segments=10,
                            segment_m=0.02,
                        )
                    )
                    self.assertTrue(arm_receipt.accepted, arm_receipt.diagnostics)
                    self.assertGreaterEqual(h1_backends["left"].world_updates, 1)
                finally:
                    h1.close()

    def test_unified_multi_tool_frames_planner_and_urdf_composer(self):
        import io
        from unittest.mock import patch
        import xml.etree.ElementTree as ET
        import yaml

        from evoab.apps.workbench import robots as robots_cli
        from evoab.embody.piper.curobo_config import (
            PIPER_GRASP_OFFSET_Z,
            build_piper_dual_curobo_config,
            build_piper_dual_curobo_robot_cfg,
            build_piper_single_curobo_robot_cfg,
            piper_curobo_template_path,
        )
        from evoab.embody.runtime import (
            ArmMountSpec,
            MultiArmIKResult,
            MultiArmPlanResult,
            compose_multi_arm_urdf,
            pose_from_matrix,
        )
        from evoab.embody.runtime.curobo_planner import _sanitize_urdf_for_curobo

        # 1. Verify packaged Piper single & unified dual YAML templates match generator output.
        single_loaded = yaml.safe_load(piper_curobo_template_path("single").read_text(encoding="utf-8"))
        self.assertEqual(single_loaded, build_piper_single_curobo_robot_cfg())
        dual_loaded = yaml.safe_load(piper_curobo_template_path("dual").read_text(encoding="utf-8"))
        self.assertEqual(dual_loaded, build_piper_dual_curobo_robot_cfg())
        dual_kin = dual_loaded["robot_cfg"]["kinematics"]
        self.assertEqual(dual_kin["base_link"], "world_base_link")
        self.assertEqual(dual_kin["tool_frames"], ["left_link6", "right_link6"])
        self.assertEqual(len(dual_kin["cspace"]["joint_names"]), 12)
        self.assertEqual(
            dual_kin["lock_joints"],
            {"left_joint7": 0.05, "left_joint8": 0.05, "right_joint7": 0.05, "right_joint8": 0.05},
        )
        # Intra-arm neighbours are ignored, while cross-arm links are NOT ignored (enabling inter-arm self-collision).
        self.assertIn("left_link5", dual_kin["self_collision_ignore"]["left_link6"])
        self.assertNotIn("right_link6", dual_kin["self_collision_ignore"]["left_link6"])

        # 2. Verify compose_multi_arm_urdf + joint_limits intersection + `evoab robots build-curobo` CLI.
        minimal_single_urdf = """<?xml version="1.0" encoding="utf-8"?>
<robot name="piper_single">
  <link name="base_link"/>
  <link name="link1"/>
  <joint name="joint1" type="revolute">
    <origin xyz="0 0 0.123" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="link1"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.618" upper="2.618" effort="100" velocity="3"/>
  </joint>
  <link name="link2"/><link name="link3"/><link name="link4"/><link name="link5"/><link name="link6"/>
  <joint name="joint2" type="revolute"><parent link="link1"/><child link="link2"/><limit lower="0" upper="3.14" effort="100" velocity="3"/></joint>
  <joint name="joint3" type="revolute"><parent link="link2"/><child link="link3"/><limit lower="-2.9671" upper="0" effort="100" velocity="3"/></joint>
  <joint name="joint4" type="revolute"><parent link="link3"/><child link="link4"/><limit lower="-1.57" upper="1.57" effort="100" velocity="3"/></joint>
  <joint name="joint5" type="revolute"><parent link="link4"/><child link="link5"/><limit lower="-1.57" upper="1.57" effort="100" velocity="3"/></joint>
  <joint name="joint6" type="revolute"><parent link="link5"/><child link="link6"/><limit lower="-3.14" upper="3.14" effort="100" velocity="0"/></joint>
</robot>
"""
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            single_urdf = root / "piper.urdf"
            single_urdf.write_text(minimal_single_urdf, encoding="utf-8")

            t_world_left = [
                [1.0, 0.0, 0.0, 0.012],
                [0.0, 1.0, 0.0, 0.595],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]
            mount_left = pose_from_matrix(t_world_left)
            self.assertAlmostEqual(mount_left.position[1], 0.595, places=6)

            composed = compose_multi_arm_urdf(
                [
                    ArmMountSpec(
                        name="left",
                        urdf_path=single_urdf,
                        mount_pose=mount_left,
                        joint_limits={"joint3": (-2.7925, 0.087), "joint6": (-1.4835, 1.4835)},
                    ),
                    ArmMountSpec(
                        name="right",
                        urdf_path=single_urdf,
                        joint_limits={"joint6": (-1.4835, 1.4835)},
                    ),
                ],
                root / "piper_dual.urdf",
            )
            self.assertEqual(composed.root_link, "world_base_link")
            self.assertEqual(len(composed.active_joints_by_arm["left"]), 6)
            tree_root = ET.parse(composed.urdf_path).getroot()
            j3_lim = tree_root.find(".//joint[@name='left_joint3']/limit")
            j6_lim = tree_root.find(".//joint[@name='left_joint6']/limit")
            assert j3_lim is not None and j6_lim is not None
            # [-2.7925, +0.087] intersected with URDF [-2.9671, 0.0] => [-2.7925, 0.0]
            self.assertAlmostEqual(float(j3_lim.attrib["lower"]), -2.7925, places=4)
            self.assertAlmostEqual(float(j3_lim.attrib["upper"]), 0.0, places=4)
            self.assertAlmostEqual(float(j6_lim.attrib["upper"]), 1.4835, places=4)
            self.assertGreater(float(j6_lim.attrib["velocity"]), 0.0)

            # Disjoint joint_limits override must raise ValueError.
            with self.assertRaises(ValueError):
                _sanitize_urdf_for_curobo(single_urdf, joint_limits={"joint2": (-1.0, -0.5)})

            # Test CLI `evoab robots build-curobo` offline multi-arm composition.
            spec_json = root / "mounts.json"
            spec_json.write_text(
                json.dumps({
                    "root_link": "world_base_link",
                    "arms": [
                        {"name": "left", "urdf_path": "piper.urdf", "mount_matrix": t_world_left},
                        {"name": "right", "urdf_path": "piper.urdf"},
                    ],
                }),
                encoding="utf-8",
            )
            cli_out_urdf = root / "cli_dual.urdf"
            cli_out_yaml = root / "cli_dual.yml"
            buf = io.StringIO()
            with patch("sys.stdout", buf):
                robots_cli.main([
                    "build-curobo",
                    "--compose-spec", str(spec_json),
                    "--single-arm-yaml", str(piper_curobo_template_path("single")),
                    "--output-urdf", str(cli_out_urdf),
                    "--output", str(cli_out_yaml),
                ])
            cli_summary = json.loads(buf.getvalue())
            self.assertEqual(cli_summary["tool_frames"], ["left_link6", "right_link6"])
            self.assertEqual(cli_summary["joint_count"], 12)
            self.assertTrue(cli_out_urdf.is_file())
            self.assertTrue(cli_out_yaml.is_file())

            # 3. Verify unified multi-tool_frames CuRoboMotionPlanner joint planning & inter-arm collision detection.
            unified_cfg = build_piper_dual_curobo_config(composed.urdf_path, wrist_camera=True)
            self.assertTrue(unified_cfg.is_unified)

            class _MockUnifiedDualBackend:
                def __init__(self) -> None:
                    self.plan_calls = 0
                    self.ik_calls = 0
                    self.world: list[CuboidObstacle] = []
                    self.closed = False
                    self.base_y = {"left": 0.60, "right": 0.0}

                def update_world(self, obstacles):
                    self.world = list(obstacles)

                def fk(self, joints):
                    return {
                        side: Pose(
                            position=(
                                0.25 + float(joints[side][0]),
                                self.base_y[side] + float(joints[side][1]),
                                0.20 + float(joints[side][2]),
                            ),
                            quaternion=(1.0, 0.0, 0.0, 0.0),
                        )
                        for side in ("left", "right")
                    }

                def _targets_collide(self, seed_joints, targets) -> bool:
                    full_fk = self.fk(seed_joints)
                    p_left = targets.get("left", full_fk["left"]).position
                    p_right = targets.get("right", full_fk["right"]).position
                    return math.dist(p_left, p_right) < 0.08

                def solve_ik(self, seed_joints, targets, *, held_sides=()):
                    self.ik_calls += 1
                    if self._targets_collide(seed_joints, targets):
                        arm = next((s for s in ("left", "right") if s not in held_sides), "left")
                        return MultiArmIKResult(success=False, reason="self_collision", arm=arm)
                    out = {side: [float(v) for v in seed_joints[side]] for side in ("left", "right")}
                    for side, pose in targets.items():
                        if side in held_sides:
                            continue
                        out[side][0] = pose.position[0] - 0.25
                        out[side][1] = pose.position[1] - self.base_y[side]
                        out[side][2] = pose.position[2] - 0.20
                    return MultiArmIKResult(success=True, joints=out, position_error_m=0.0, rotation_error_rad=0.0)

                def plan_multi(self, start_joints, targets, *, held_sides=()):
                    self.plan_calls += 1
                    ik_res = self.solve_ik(start_joints, targets, held_sides=held_sides)
                    if not ik_res.success or ik_res.joints is None:
                        return MultiArmPlanResult(
                            success=False,
                            reason=ik_res.reason,
                            arm=ik_res.arm,
                            message="Inter-arm self-collision detected in unified multi-arm planner",
                            planning_time_s=0.005,
                        )
                    goal = ik_res.joints
                    traj = []
                    for step in (1, 2):
                        alpha = step / 2.0
                        traj.append({
                            side: (
                                [float(v) for v in start_joints[side]]
                                if side in held_sides
                                else [float(a) + (float(b) - float(a)) * alpha for a, b in zip(start_joints[side], goal[side])]
                            )
                            for side in ("left", "right")
                        })
                    return MultiArmPlanResult(success=True, trajectory=traj, dt_s=0.04, planning_time_s=0.008)

                def close(self) -> None:
                    self.closed = True

            mock_unified = _MockUnifiedDualBackend()
            u_planner = CuRoboMotionPlanner(unified_cfg, unified_backend_factory=lambda _c: mock_unified)
            self.assertTrue(u_planner.is_unified)
            zeros = {"left": [0.0] * 6, "right": [0.0] * 6}
            poses0 = u_planner.fk(zeros)
            # link6 z=0.20 + tool_pose_offset (+0.135 m Z) => grasp z=0.335 m.
            self.assertAlmostEqual(poses0["left"].position[2], 0.20 + PIPER_GRASP_OFFSET_Z, places=6)

            # Simultaneous 2-arm move uses ONE joint plan_multi call and subdivides in lockstep.
            dual_plan = u_planner.plan_path(
                zeros,
                {
                    "left": Pose(position=(0.45, 0.55, 0.335), quaternion=(1.0, 0.0, 0.0, 0.0)),
                    "right": Pose(position=(0.35, 0.05, 0.335), quaternion=(1.0, 0.0, 0.0, 0.0)),
                },
                max_joint_step_rad=0.06,
            )
            self.assertIsInstance(dual_plan, PlannedPath)
            assert isinstance(dual_plan, PlannedPath)
            self.assertEqual(mock_unified.plan_calls, 1)
            self.assertEqual(dual_plan.diagnostics["mode"], "unified_multi_arm")
            # Left delta is 0.20 rad, right delta is 0.10 rad -> lockstep ratio delta_L / delta_R == 2.0 at every waypoint!
            for wp in dual_plan.waypoints:
                self.assertAlmostEqual(wp["left"][0], 2.0 * wp["right"][0], places=6)

            # Crossing both arms into the same 3D point triggers native inter-arm self_collision in check_joint_pose_path & plan_path!
            clash_pose = Pose(position=(0.35, 0.30, 0.335), quaternion=(1.0, 0.0, 0.0, 0.0))
            clash_check = u_planner.check_joint_pose_path(zeros, [{"left": clash_pose, "right": clash_pose}])
            self.assertIsNotNone(clash_check)
            assert clash_check is not None
            self.assertEqual(clash_check.reason, "self_collision")

            clash_plan = u_planner.plan_path(zeros, {"left": clash_pose, "right": clash_pose})
            self.assertIsInstance(clash_plan, PlanningFailure)
            assert isinstance(clash_plan, PlanningFailure)
            self.assertEqual(clash_plan.reason, "self_collision")
            u_planner.close()
            self.assertTrue(mock_unified.closed)

    def test_piper_can_driver_and_hardware_wholepath_over_http_v4(self):
        import struct

        from evoab.embody.piper.can_driver import (
            FEEDBACK_CAN_IDS,
            PiperArmChannelConfig,
            PiperCanConfig,
            PiperCanDriver,
            PiperChannelFeedback,
            decode_piper_can_fragments,
        )
        from evoab.embody.piper.curobo_config import build_piper_dual_curobo_config
        from evoab.embody.piper.server import PiperHardwareConfig, build_piper_hardware_adapter
        from evoab.embody.runtime import MultiArmIKResult, MultiArmPlanResult

        # 1. Verify raw CAN 0x2A1..0x2A8 decoder (joints in millidegrees, gripper width in micrometres).
        now_m = time.monotonic()
        fragments = {
            0x2A1: (now_m, bytes([0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00])),
            0x2A2: (now_m, struct.pack(">ii", 250_000, 0)),
            0x2A3: (now_m, struct.pack(">ii", 200_000, 0)),
            0x2A4: (now_m, struct.pack(">ii", 0, 0)),
            0x2A5: (now_m, struct.pack(">ii", 10_000, 20_000)),
            0x2A6: (now_m, struct.pack(">ii", -30_000, 0)),
            0x2A7: (now_m, struct.pack(">ii", 0, 45_000)),
            0x2A8: (now_m, struct.pack(">ihBB", 35_000, 1000, 0, 0)),
        }
        decoded = decode_piper_can_fragments(fragments)
        self.assertTrue(decoded.can_control)
        self.assertTrue(decoded.joint_mode)
        self.assertFalse(decoded.fault)
        self.assertAlmostEqual(decoded.joints_rad[0], math.radians(10.0), places=6)
        self.assertAlmostEqual(decoded.joints_rad[5], math.radians(45.0), places=6)
        self.assertAlmostEqual(decoded.gripper_width_m, 0.035, places=6)

        # 2. Verify read-only probe mode never constructs any command writer, and supervised mode executes wholepath + stall detection.
        class _SimPiperBus:
            def __init__(self, *, stall_at_width_m: float | None = None) -> None:
                self.joints = [0.0, 0.2, -0.4, 0.0, 0.0, 0.0]
                self.width_m = 0.070
                self.stall_at_width_m = stall_at_width_m
                self.fault = False
                self.writes = 0
                self.holds = 0

            def read(self) -> PiperChannelFeedback:
                return PiperChannelFeedback(
                    joints_rad=tuple(self.joints),  # type: ignore[arg-type]
                    gripper_width_m=self.width_m,
                    gripper_force_n=1.0,
                    can_control=True,
                    joint_mode=True,
                    fault=self.fault,
                    fault_detail="overcurrent" if self.fault else None,
                    motion_status_code=0,
                    received_at=time.time(),
                    receive_skew_s=0.001,
                )

            def send_joints_and_gripper(self, joints_rad, *, opening_m, effort_n, speed_percent) -> None:
                del effort_n, speed_percent
                self.writes += 1
                self.joints = [float(q) for q in joints_rad]
                if opening_m is not None:
                    if self.stall_at_width_m is not None:
                        self.width_m = max(self.stall_at_width_m, float(opening_m))
                    else:
                        self.width_m = float(opening_m)

            def hold_joints(self, joints_rad, *, speed_percent) -> None:
                del speed_percent
                self.holds += 1
                self.joints = [float(q) for q in joints_rad]

            def close(self) -> None:
                pass

        self.assertEqual(len(FEEDBACK_CAN_IDS), 8)
        buses = {
            "left": _SimPiperBus(stall_at_width_m=0.028),
            "right": _SimPiperBus(),
        }
        can_cfg = PiperCanConfig(
            channels={
                "left": PiperArmChannelConfig(interface="can0"),
                "right": PiperArmChannelConfig(interface="can1"),
            },
            path_waypoint_period_s=0.005,
            poll_interval_s=0.005,
            gripper_stall_window_s=0.03,
            settle_timeout_s=0.3,
        )

        writer_constructed = False

        def _forbid_writer(_side, _ch):
            nonlocal writer_constructed
            writer_constructed = True
            raise AssertionError("Read-only allow_motion=False must never instantiate a CAN writer")

        ro_driver = PiperCanDriver(
            can_cfg,
            allow_motion=False,
            reader_factory=lambda side, _ch: buses[side],
            writer_factory=_forbid_writer,
        )
        self.assertFalse(writer_constructed)
        ro_state = ro_driver.read_state()
        self.assertTrue(ro_state.health.ready)
        self.assertAlmostEqual(ro_state.arms["left"].gripper, 1.0, places=4)
        ro_driver.close()

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            u_cfg = build_piper_dual_curobo_config(root / "piper_dual.urdf")

            class _LinearDualPiperBackend:
                def __init__(self) -> None:
                    self.base_y = {"left": 0.60, "right": 0.0}

                def fk(self, joints):
                    return {
                        s: Pose(
                            position=(
                                0.30 + float(joints[s][0]),
                                self.base_y[s] + float(joints[s][1]) - (0.2 if s == "left" else 0.2),
                                0.15 + float(joints[s][2]) + 0.4,
                            ),
                            quaternion=(1.0, 0.0, 0.0, 0.0),
                        )
                        for s in ("left", "right")
                    }

                def solve_ik(self, seed_joints, targets, *, held_sides=()):
                    out = {s: [float(v) for v in seed_joints[s]] for s in ("left", "right")}
                    for s, p in targets.items():
                        if s in held_sides:
                            continue
                        q0 = p.position[0] - 0.30
                        if abs(q0) > math.radians(140.0):
                            return MultiArmIKResult(success=False, reason="joint_limits", arm=s)
                        out[s][0] = q0
                    return MultiArmIKResult(success=True, joints=out)

                def plan_multi(self, start_joints, targets, *, held_sides=()):
                    ik = self.solve_ik(start_joints, targets, held_sides=held_sides)
                    if not ik.success or ik.joints is None:
                        return MultiArmPlanResult(success=False, reason=ik.reason, arm=ik.arm)
                    goal = ik.joints
                    traj = [
                        {
                            s: [float(a) + (float(b) - float(a)) * alpha for a, b in zip(start_joints[s], goal[s])]
                            for s in ("left", "right")
                        }
                        for alpha in (0.5, 1.0)
                    ]
                    return MultiArmPlanResult(success=True, trajectory=traj, dt_s=0.005)

                def close(self) -> None:
                    pass

            planner = CuRoboMotionPlanner(u_cfg, unified_backend_factory=lambda _c: _LinearDualPiperBackend())
            rw_driver = PiperCanDriver(
                can_cfg,
                allow_motion=True,
                reader_factory=lambda side, _ch: buses[side],
                writer_factory=lambda side, _ch: buses[side],
            )
            hw_cfg = PiperHardwareConfig(arms=can_cfg, planner=u_cfg)
            adapter = build_piper_hardware_adapter(
                hw_cfg,
                episode_id="ep_piper_wp",
                task="piper_dual_test",
                instruction="Move Piper left arm and grasp object.",
                allow_motion=True,
                driver=rw_driver,
                planner=planner,
            )
            url, stop_http = _start_http_service(adapter, root / "service_artifacts")
            try:
                client = EnvironmentClient(url)
                connected = client.connect()
                episode = Episode(client, connected, root / "run", artifacts=ArtifactStore(root / "artifacts"))
                tools = GripperTools(episode)

                start_p = episode.state.arms["left"].control_pose.position
                move_res = tools.move(
                    targets=[{"arm": "left", "pose": [start_p[0] + 0.12, start_p[1], start_p[2], 0.0, 0.0, 0.0]}],
                    max_steps=30,
                )
                self.assertTrue(move_res.success, move_res.to_dict())
                self.assertEqual(move_res.extra["feedback"]["execution"], "wholepath")
                self.assertTrue(move_res.extra["feedback"]["pose_reached"])
                self.assertGreaterEqual(buses["left"].writes, 2)

                # Closing left gripper onto simulated 28 mm object reports opening_stalled cleanly.
                grip_res = tools.set_gripper(targets=[{"arm": "left", "gripper": "close"}], max_steps=20)
                self.assertTrue(grip_res.success, grip_res.to_dict())
                self.assertEqual(grip_res.extra["feedback"]["stop_reason"], "opening_stalled")
                self.assertEqual(grip_res.extra["feedback"]["arms"]["left"]["opening_status"], "stalled")
            finally:
                stop_http()


if __name__ == "__main__":
    unittest.main(verbosity=2)

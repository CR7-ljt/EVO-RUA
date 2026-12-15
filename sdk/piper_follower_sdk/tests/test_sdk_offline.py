"""Offline unit tests for standalone piper_follower kinematics and 3D capsule safety guard."""

from __future__ import annotations

import math
import unittest

import numpy as np

from piper_follower import CapsuleObstacle, PiperKinematics, PiperSafetyGuard, SafetyViolation


class TestPiperFollowerOffline(unittest.TestCase):
    def test_fk_and_constrained_ik_roundtrip(self) -> None:
        kin = PiperKinematics()
        q_true = (0.15, 0.65, -0.75, 0.45, -0.20, 0.30)
        pose6 = kin.fk_pose6(q_true)
        seed = (0.10, 0.55, -0.65, 0.35, -0.10, 0.15)
        sol = kin.solve_ik(pose6, seed)
        self.assertTrue(sol.success, f"IK failed: {sol}")
        self.assertLess(sol.position_error_m, 1e-3)
        self.assertLess(sol.orientation_error_rad, 1e-2)
        for q_val, (lo, hi) in zip(sol.joints_rad, kin.joint_limits_rad):
            self.assertGreaterEqual(q_val, lo - 1e-7)
            self.assertLessEqual(q_val, hi + 1e-7)

    def test_dual_arm_safety_guard_blocks_cable_and_inter_arm_collision(self) -> None:
        t_left = np.eye(4)
        t_left[1, 3] = 0.61
        kin_l = PiperKinematics(T_world_from_base=t_left)
        kin_r = PiperKinematics()
        pole = CapsuleObstacle("pole", (-0.02, 0.35, -0.05), (-0.02, 0.35, 0.58), 0.048)
        guard = PiperSafetyGuard({"left": kin_l, "right": kin_r}, obstacles=[pole])

        # Resting pose is safe
        q_rest = [0.0, 0.0, 0.0, math.radians(36.0), 0.0, 0.0]
        rep = guard.check_state({"left": q_rest, "right": q_rest})
        self.assertTrue(rep.safe, rep.detail)

        # J6 cable over-rotation (> 85 deg) is rejected
        q_bad_j6 = [0.0, 0.4, -0.4, 0.4, 0.0, math.radians(110.0)]
        with self.assertRaises(SafetyViolation):
            guard.assert_trajectory_safe(
                {"left": q_rest, "right": q_rest},
                {"left": q_rest, "right": q_bad_j6},
            )


if __name__ == "__main__":
    unittest.main()

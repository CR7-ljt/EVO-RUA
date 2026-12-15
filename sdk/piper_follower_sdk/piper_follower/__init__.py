"""Standalone AgileX Piper follower-arm control & multi-view RGB-D vision SDK."""

from .cameras import CameraFrame, CameraRig, CameraSpec
from .can_bus import (
    MotorDriverStatus,
    PassiveCanReader,
    PiperBusSnapshot,
    PiperSdkActuator,
    discover_usb_can_interfaces,
    resolve_arm_can_interfaces,
)
from .kinematics import (
    DEFAULT_CABLE_JOINT_LIMITS_DEG,
    DEFAULT_TCP_OFFSET_Z_M,
    IKSolution,
    KinematicChainResult,
    PiperKinematics,
    matrix_to_pose6,
    pose6_to_matrix,
)
from .safety import CapsuleObstacle, PiperSafetyGuard, SafetyReport, SafetyViolation, WorkspaceBox
from .station import ArmSpec, ArmState, PiperStation, StationObservation

__all__ = [
    "ArmSpec",
    "ArmState",
    "CameraFrame",
    "CameraRig",
    "CameraSpec",
    "CapsuleObstacle",
    "DEFAULT_CABLE_JOINT_LIMITS_DEG",
    "DEFAULT_TCP_OFFSET_Z_M",
    "IKSolution",
    "KinematicChainResult",
    "MotorDriverStatus",
    "PassiveCanReader",
    "PiperBusSnapshot",
    "PiperKinematics",
    "PiperSafetyGuard",
    "PiperSdkActuator",
    "PiperStation",
    "SafetyReport",
    "SafetyViolation",
    "StationObservation",
    "WorkspaceBox",
    "discover_usb_can_interfaces",
    "matrix_to_pose6",
    "pose6_to_matrix",
    "resolve_arm_can_interfaces",
]

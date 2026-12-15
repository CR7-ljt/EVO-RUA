# `piper-follower-sdk` (`piper_follower`)

Standalone, zero-framework-coupling Python SDK for **AgileX Piper / PiPER X follower-arm control** and **multi-view RGB-D vision** (`Intel RealSense` + `Orbbec DaBai DC1` + `OpenCV UVC`).

Core dependencies are **only `numpy` and `opencv-python`** (no `EvoAB`, `LeRobot`, `Pinocchio`, `SciPy`, or GPU runtime required). Hardware actuation and RealSense streaming load `piper_sdk` and `pyrealsense2` lazily on demand.

---

## 1. Installation

```bash
pip install -e ".[hardware]"

# Optional: compile native C++17 bridge if an Orbbec DaBai DC1 wrist camera is attached
ORBBEC_SDK_V1_ROOT=/path/to/OrbbecSDK_v1.10.x/SDK ./build_orbbec_bridge.sh
```

---

## 2. Python API Quickstart

### A. Read-Only Follower State + 3-View RGB-D Capture (0 CAN Frames Transmitted)

```python
from piper_follower import PiperStation

# read_only=True (default): passive SocketCAN listener (0x2A1..0x2A8, 0x261..0x266) + RGB-D cameras
with PiperStation.from_json("configs/station_4090a.json", read_only=True) as station:
    obs = station.capture_observation()

    for side, arm in obs.arms.items():
        print(side, arm.interface, arm.ctrl_mode, "joints_deg=", arm.joints_deg)
        print("  world TCP [x,y,z,r,p,y]=", arm.tcp_pose6_world, "gripper_m=", arm.gripper_width_m)

    for name, frame in obs.cameras.items():
        # Moving wrist cameras with T_link6_from_optical automatically get live T_world_from_optical!
        print(name, frame.rgb.shape, None if frame.depth_m is None else frame.depth_m.shape)
```

### B. Supervised Follower-Arm Motion & Gripper Control

```python
from piper_follower import PiperStation

with PiperStation.from_json("configs/station_4090a.json", read_only=False, enable_cameras=False) as station:
    # 1. Zero-jump transition from TEACH (0x02) / STANDBY (0x00) to CAN_CTRL (0x01, MOVE_J)
    station.enable_can_control()

    # 2. Smooth joint-space move (25-step 3D capsule + cable J6 in [-85, +85] deg preflight before CAN TX)
    station.move_joints({"right": [2.5, 18.0, -15.0, 38.0, 3.0, 0.0]}, unit="deg", speed_pct=15, duration_s=1.8)

    # 3. World-frame Cartesian TCP move [x, y, z, roll, pitch, yaw] (m, rad) via constrained 6-DoF IK
    cur = station.read_arms()["right"].tcp_pose6_world
    goal = (cur[0] + 0.03, cur[1], cur[2] + 0.05, cur[3], cur[4], cur[5])
    station.move_pose({"right": goal}, speed_pct=15, duration_s=1.6)

    # 4. Parallel gripper control in meters (0.0 closed .. 0.070 open)
    station.set_gripper({"right": 0.035}, effort_n=1.2)
    station.close_gripper("right")

    # 5. Low-latency single-step streaming for real-time VLA / teleop follower loops
    # station.stream_joints({"left": q_left_rad, "right": q_right_rad}, grippers_m={"left": 0.04, "right": 0.0})
```

---

## 3. CLI Usage

```bash
# Read-only CAN + FK + 3D safety status (0 CAN frames transmitted)
piper-follower --config configs/station_4090a.json status --with-cameras

# Capture one synchronized RGB + 16-bit millimeter Depth PNG frame from all 3 cameras
piper-follower --config configs/station_4090a.json capture --out-dir ./frames_out

# Commission CAN_CTRL mode in-place (0.000 deg jump)
piper-follower --config configs/station_4090a.json enable --arm all
```

---

## 4. Module Layout

| Module | Responsibility |
|---|---|
| `piper_follower.can_bus` | USB-CAN serial auto-discovery (`can0`/`can1` swap-proof), 200 Hz stdlib `PF_CAN` passive reader, and zero-jump `piper_sdk` actuator |
| `piper_follower.kinematics` | Pure-NumPy analytical Piper 6-DoF URDF forward kinematics, geometric Jacobian, and box-constrained damped-least-squares IK |
| `piper_follower.safety` | Pure-NumPy 7-capsule per-arm 3D collision & cable-limit (`J6 ∈ [-85°, +85°]`) pre-motion trajectory guard |
| `piper_follower.cameras` | Unified `CameraRig` for `RealSense` (`D435I` / `D405`), `Orbbec DaBai DC1` (rectified aligned RGB-D), and `OpenCV UVC` |
| `piper_follower.station` | Context-managed `PiperStation` combining synchronized arm state, dynamic wrist-camera world extrinsics, and guarded control |

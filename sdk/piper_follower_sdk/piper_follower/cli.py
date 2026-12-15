"""Command-line tool for inspecting and operating an AgileX Piper follower station."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .station import PiperStation


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Standalone AgileX Piper follower-arm & RGB-D vision CLI.")
    parser.add_argument("--config", type=Path, required=True, help="Path to station JSON profile")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_status = sub.add_parser("status", help="Read passive CAN arm state, FK poses, and safety clearance (0 CAN TX)")
    p_status.add_argument("--with-cameras", action="store_true", help="Also verify configured camera streams")

    p_cap = sub.add_parser("capture", help="Capture one synchronized RGB-D frame from all configured cameras")
    p_cap.add_argument("--out-dir", type=Path, required=True, help="Directory to save RGB & 16-bit mm Depth PNGs")

    p_en = sub.add_parser("enable", help="Zero-jump switch follower arm(s) from TEACH/STANDBY to CAN_CTRL")
    p_en.add_argument("--arm", choices=["left", "right", "all"], default="all")

    p_mj = sub.add_parser("move-joints", help="Move one arm to 6 target joint angles (degrees)")
    p_mj.add_argument("--arm", required=True)
    p_mj.add_argument("--joints-deg", nargs=6, type=float, required=True)
    p_mj.add_argument("--speed-pct", type=int, default=15)
    p_mj.add_argument("--duration-s", type=float, default=1.8)

    p_mp = sub.add_parser("move-pose", help="Move one arm's fingertip TCP to world [x y z roll pitch yaw] (m, rad)")
    p_mp.add_argument("--arm", required=True)
    p_mp.add_argument("--pose6", nargs=6, type=float, required=True)
    p_mp.add_argument("--speed-pct", type=int, default=15)
    p_mp.add_argument("--duration-s", type=float, default=1.8)

    p_gr = sub.add_parser("gripper", help="Set parallel gripper opening in millimeters (0..70)")
    p_gr.add_argument("--arm", required=True)
    p_gr.add_argument("--width-mm", type=float, required=True)
    p_gr.add_argument("--effort-n", type=float, default=1.2)

    args = parser.parse_args(argv)
    read_only = args.cmd in ("status", "capture")
    enable_cameras = args.cmd == "capture" or (args.cmd == "status" and args.with_cameras)

    with PiperStation.from_json(args.config, read_only=read_only, enable_cameras=enable_cameras) as station:
        if args.cmd == "status":
            obs = station.capture_observation() if enable_cameras else None
            arms = obs.arms if obs is not None else station.read_arms()
            safety = obs.safety if obs is not None else station.check_current_safety()
            payload = {
                "safety": {"safe": safety.safe, "min_clearance_mm": round(safety.min_clearance_mm, 2), "detail": safety.detail},
                "arms": {
                    s: {
                        "interface": st.interface,
                        "ctrl_mode": st.ctrl_mode,
                        "can_control": st.can_control,
                        "joint_mode": st.joint_mode,
                        "fault": st.fault,
                        "joints_deg": [round(v, 2) for v in st.joints_deg],
                        "tcp_pose6_world": [round(v, 5) for v in st.tcp_pose6_world],
                        "gripper_width_mm": round(st.gripper_width_m * 1000.0, 2),
                    }
                    for s, st in arms.items()
                },
                "cameras": (
                    {k: {"shape": list(f.rgb.shape), "has_depth": f.depth_m is not None} for k, f in obs.cameras.items()}
                    if obs is not None
                    else {}
                ),
            }
            print(json.dumps(payload, indent=2, ensure_ascii=False))

        elif args.cmd == "capture":
            import cv2

            args.out_dir.mkdir(parents=True, exist_ok=True)
            obs = station.capture_observation()
            meta = {"timestamp_s": obs.timestamp_s, "cameras": {}}
            for name, frame in obs.cameras.items():
                rgb_file = f"{name}_rgb.png"
                cv2.imwrite(str(args.out_dir / rgb_file), cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR))
                depth_file = None
                if frame.depth_mm_u16 is not None:
                    depth_file = f"{name}_depth_16bit_mm.png"
                    cv2.imwrite(str(args.out_dir / depth_file), frame.depth_mm_u16)
                meta["cameras"][name] = {
                    "role": frame.role,
                    "shape": list(frame.rgb.shape),
                    "rgb_file": rgb_file,
                    "depth_file": depth_file,
                    "intrinsic_K": None if frame.intrinsic_K is None else frame.intrinsic_K.tolist(),
                    "T_world_from_optical": None if frame.T_world_from_optical is None else frame.T_world_from_optical.tolist(),
                }
            (args.out_dir / "capture_meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
            print(json.dumps(meta, indent=2, ensure_ascii=False))

        elif args.cmd == "enable":
            sides = None if args.arm == "all" else [args.arm]
            after = station.enable_can_control(sides)
            print(json.dumps({s: {"ctrl_mode": st.ctrl_mode, "joints_deg": [round(v, 2) for v in st.joints_deg]} for s, st in after.items()}, indent=2))

        elif args.cmd == "move-joints":
            after = station.move_joints({args.arm: args.joints_deg}, unit="deg", speed_pct=args.speed_pct, duration_s=args.duration_s)
            st = after[args.arm]
            print(json.dumps({"arm": args.arm, "joints_deg": [round(v, 2) for v in st.joints_deg], "tcp_pose6_world": [round(v, 5) for v in st.tcp_pose6_world]}, indent=2))

        elif args.cmd == "move-pose":
            after = station.move_pose({args.arm: args.pose6}, speed_pct=args.speed_pct, duration_s=args.duration_s)
            st = after[args.arm]
            print(json.dumps({"arm": args.arm, "joints_deg": [round(v, 2) for v in st.joints_deg], "tcp_pose6_world": [round(v, 5) for v in st.tcp_pose6_world]}, indent=2))

        elif args.cmd == "gripper":
            after = station.set_gripper({args.arm: args.width_mm / 1000.0}, effort_n=args.effort_n)
            print(json.dumps({"arm": args.arm, "gripper_width_mm": round(after[args.arm].gripper_width_m * 1000.0, 2)}, indent=2))


if __name__ == "__main__":
    main()

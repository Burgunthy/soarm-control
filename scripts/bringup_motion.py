#!/usr/bin/env python3
"""Safe SO-101 single-arm bring-up motion script (Stage 2 abort-test & Stage 3 Hello World).

Implements R1-R6 motor safety invariants without requiring a USB camera:
  - R2: --dry-run validates bounds, step limits, and speeds with zero hardware contact.
  - R3: q + Enter (or Ctrl-C) immediately unwinds smoothly along travelled waypoints to rest_pose.
  - R4: Verifies return to rest_pose within 5.0 deg before disabling Torque_Enable;
        if unverified, leaves torque ON with an explicit human warning.
  - R5: Cosine-eased interpolation <= 25 deg/s (hard ceiling 90 deg/s), <= 20 deg/step,
        >= 5 deg joint margin on moved joints (never blocking departure from / return to rest_pose).
  - R6: Read-only pre-flight checks all 6 STS3215 servos answer with Torque_Enable == 0
        before energizing torque.

Usage:
  uv run python scripts/bringup_motion.py --mode abort-test --dry-run
  uv run python scripts/bringup_motion.py --mode abort-test
  uv run python scripts/bringup_motion.py --mode hello-world --dry-run
  uv run python scripts/bringup_motion.py --mode hello-world
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import select
import signal
import sys
import time
from pathlib import Path
from typing import Any

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

BODY_JOINTS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
]
ALL_MOTORS = BODY_JOINTS + ["gripper"]

DEFAULT_ROBOT_ID = "my_follower"
DEFAULT_SNAPSHOT = Path("data/stage1/motors_readonly.json")
DEFAULT_CALIBRATION = (
    Path.home() / ".cache/huggingface/lerobot/calibration/robots/so_follower/my_follower.json"
)


def autodetect_port() -> str:
    candidates = sorted(glob.glob("/dev/tty.usb*") + glob.glob("/dev/ttyACM*"))
    if len(candidates) == 1:
        return candidates[0]
    if not candidates:
        raise RuntimeError(
            "No USB serial device found (/dev/tty.usb* or /dev/ttyACM*). Pass --port explicitly."
        )
    raise RuntimeError(f"Multiple serial ports found ({candidates}). Pass --port explicitly.")

MAX_STEP_DEG = 20.0
MAX_SPEED_DEG_PER_SEC = 25.0
JOINT_MARGIN_DEG = 5.0
REST_TOLERANCE_DEG = 5.0
CONTROL_HZ = 25.0
TICKS_PER_DEG = 4095.0 / 360.0


class AbortWatcher:
    """Monitors stdin for 'q' + Enter and SIGINT (Ctrl-C) to trigger R3 smooth unwind."""

    def __init__(self) -> None:
        self.aborted = False
        self.reason = ""
        self._prev_sigint = signal.getsignal(signal.SIGINT)
        signal.signal(signal.SIGINT, self._handle_sigint)

    def _handle_sigint(self, _signum: int, _frame: Any) -> None:
        self.aborted = True
        self.reason = "SIGINT (Ctrl-C)"

    def poll(self) -> bool:
        if self.aborted:
            return True
        try:
            if sys.stdin and not sys.stdin.closed and sys.stdin.isatty():
                ready, _, _ = select.select([sys.stdin], [], [], 0.0)
                if ready:
                    line = sys.stdin.readline().strip().lower()
                    if line == "q":
                        self.aborted = True
                        self.reason = "q + Enter"
        except (OSError, ValueError):
            pass
        return self.aborted

    def restore(self) -> None:
        signal.signal(signal.SIGINT, self._prev_sigint)


def load_calibration_bounds_deg(calib_path: Path) -> dict[str, tuple[float, float]]:
    """Compute calibrated [min_deg, max_deg] for body joints and [0, 100] for gripper."""
    data = json.loads(calib_path.read_text(encoding="utf-8"))
    bounds: dict[str, tuple[float, float]] = {}
    for joint in BODY_JOINTS:
        entry = data[joint]
        rmin = float(entry["range_min"])
        rmax = float(entry["range_max"])
        mid = 0.5 * (rmin + rmax)
        bounds[joint] = ((rmin - mid) / TICKS_PER_DEG, (rmax - mid) / TICKS_PER_DEG)
    bounds["gripper"] = (0.0, 100.0)
    return bounds


def load_rest_pose_from_snapshot(snapshot_path: Path) -> dict[str, float]:
    data = json.loads(snapshot_path.read_text(encoding="utf-8"))
    return {k: float(data["rest_pose"][k]) for k in ALL_MOTORS}


def plan_waypoints(
    mode: str, rest_pose: dict[str, float]
) -> list[tuple[str, dict[str, float], float]]:
    """Return list of (label, target_pose, hold_sec) waypoints."""
    if mode == "abort-test":
        nudged = dict(rest_pose)
        nudged["shoulder_pan"] = rest_pose["shoulder_pan"] + 5.0
        return [
            ("nudge +5 deg shoulder_pan", nudged, 2.0),
            ("return to rest_pose", dict(rest_pose), 0.3),
        ]
    if mode == "hello-world":
        midpoint = {
            "shoulder_pan": 0.0,
            "shoulder_lift": 0.0,
            "elbow_flex": 0.0,
            "wrist_flex": 0.0,
            "wrist_roll": 0.0,
            "gripper": 40.0,
        }
        jaw_open = dict(midpoint, gripper=80.0)
        jaw_close = dict(midpoint, gripper=10.0)
        return [
            ("move to calibration midpoint (0 deg)", midpoint, 0.5),
            ("open gripper (80%)", jaw_open, 0.4),
            ("close gripper (10%)", jaw_close, 0.4),
            ("return to rest_pose", dict(rest_pose), 0.5),
        ]
    raise ValueError(f"Unsupported mode: {mode}")


def validate_plan(
    rest_pose: dict[str, float],
    waypoints: list[tuple[str, dict[str, float], float]],
    bounds: dict[str, tuple[float, float]],
    max_speed: float,
) -> dict[str, Any]:
    """Validate R5 limits and compute peak speeds and segment durations."""
    prev = dict(rest_pose)
    summary_segments = []
    total_move_sec = 0.0
    total_hold_sec = 0.0

    for label, target, hold_sec in waypoints:
        is_return_rest = all(abs(target[k] - rest_pose[k]) < 1e-3 for k in ALL_MOTORS)
        deltas = {k: target[k] - prev[k] for k in ALL_MOTORS}
        max_body_delta = max(abs(deltas[k]) for k in BODY_JOINTS)
        max_all_delta = max(abs(deltas[k]) for k in ALL_MOTORS)

        # Check joint bounds with 5 deg margin for moved joints (except exact rest_pose)
        if not is_return_rest:
            for j in BODY_JOINTS:
                if abs(deltas[j]) < 1e-3:
                    continue
                lo, hi = bounds[j]
                if not (lo + JOINT_MARGIN_DEG <= target[j] <= hi - JOINT_MARGIN_DEG):
                    raise ValueError(
                        f"[R5 FAIL] '{label}' joint {j}={target[j]:.2f} deg outside "
                        f"safe margin [{lo + JOINT_MARGIN_DEG:.1f}, {hi - JOINT_MARGIN_DEG:.1f}]"
                    )
            if not (0.0 <= target["gripper"] <= 100.0):
                raise ValueError(f"[R5 FAIL] '{label}' gripper={target['gripper']:.1f} out of [0,100]")

        # Cosine-eased peak velocity = (pi / 2) * (delta / duration)
        # Ensure peak_vel <= max_speed and per-step delta <= MAX_STEP_DEG
        min_dur_speed = (math.pi / 2.0) * max(max_body_delta, 0.5 * abs(deltas["gripper"])) / max_speed
        duration = max(0.8, min_dur_speed)
        n_steps = max(1, int(math.ceil(duration * CONTROL_HZ)))
        # Verify worst single-step increment <= MAX_STEP_DEG
        max_step = max_all_delta * (math.pi / 2.0) / n_steps
        if max_step > MAX_STEP_DEG:
            raise ValueError(f"[R5 FAIL] '{label}' step {max_step:.2f} deg > {MAX_STEP_DEG} deg")

        peak_body_speed = (math.pi / 2.0) * max_body_delta / duration
        summary_segments.append(
            {
                "label": label,
                "duration_s": round(duration, 2),
                "hold_s": hold_sec,
                "max_body_delta_deg": round(max_body_delta, 2),
                "peak_body_speed_deg_s": round(peak_body_speed, 2),
                "steps": n_steps,
            }
        )
        total_move_sec += duration
        total_hold_sec += hold_sec
        prev = dict(target)

    return {
        "valid": True,
        "max_speed_cap_deg_s": max_speed,
        "total_duration_s": round(total_move_sec + total_hold_sec, 2),
        "segments": summary_segments,
    }


def read_pose(robot: SO101Follower) -> dict[str, float]:
    obs = robot.get_observation()
    return {k: float(obs[f"{k}.pos"]) for k in ALL_MOTORS}


def send_pose(robot: SO101Follower, pose: dict[str, float]) -> None:
    robot.send_action({f"{k}.pos": float(pose[k]) for k in ALL_MOTORS})


def move_smooth(
    robot: SO101Follower,
    start_pose: dict[str, float],
    target_pose: dict[str, float],
    max_speed: float,
    watcher: AbortWatcher | None,
    record_waypoints: list[dict[str, float]] | None = None,
) -> tuple[dict[str, float], bool]:
    """Cosine-eased interpolation between start_pose and target_pose. Returns (final_pose, aborted)."""
    deltas = {k: target_pose[k] - start_pose[k] for k in ALL_MOTORS}
    max_body_delta = max(abs(deltas[k]) for k in BODY_JOINTS)
    duration = max(
        0.8, (math.pi / 2.0) * max(max_body_delta, 0.5 * abs(deltas["gripper"])) / max_speed
    )
    n_steps = max(1, int(math.ceil(duration * CONTROL_HZ)))
    dt = duration / n_steps
    last_cmd = dict(start_pose)

    for step in range(1, n_steps + 1):
        if watcher is not None and watcher.poll():
            return last_cmd, True
        alpha = 0.5 * (1.0 - math.cos(math.pi * step / n_steps))
        cmd = {k: start_pose[k] + alpha * deltas[k] for k in ALL_MOTORS}
        send_pose(robot, cmd)
        last_cmd = cmd
        if record_waypoints is not None and (step % 5 == 0 or step == n_steps):
            record_waypoints.append(dict(cmd))
        time.sleep(dt)

    return last_cmd, False


def preflight_motors_readonly(port: str, robot_id: str) -> None:
    """R6 motor pre-flight: confirm all 6 STS3215 motors answer and Torque_Enable == 0."""
    cfg = SO101FollowerConfig(
        port=port,
        id=robot_id,
        use_degrees=True,
        disable_torque_on_disconnect=False,
    )
    probe = SO101Follower(cfg)
    probe.bus.connect(handshake=False)
    try:
        for name in ALL_MOTORS:
            torque = int(probe.bus.read("Torque_Enable", name, normalize=False))
            pos = int(probe.bus.read("Present_Position", name, normalize=False))
            if torque != 0:
                raise RuntimeError(
                    f"[R6 FAIL] Motor '{name}' has Torque_Enable={torque} (expected 0 before start)."
                )
            print(f"  [R6 OK] {name:14s}: raw={pos:4d}, Torque_Enable=0")
    finally:
        probe.bus.disconnect(disable_torque=False)


def safe_return_and_disconnect(
    robot: SO101Follower,
    rest_pose: dict[str, float],
    travelled_waypoints: list[dict[str, float]],
    max_speed: float,
) -> bool:
    """R3/R4: Unwind smoothly back to rest_pose, verify Present_Position, then disable torque."""
    try:
        current = read_pose(robot)
        # Unwind backwards through recorded waypoints if we moved far
        if travelled_waypoints:
            print("[R3/R4] Unwinding smoothly back to rest_pose...")
            cur = current
            for wp in reversed(travelled_waypoints[::3]):
                cur, _ = move_smooth(robot, cur, wp, max_speed=max_speed, watcher=None)
            move_smooth(robot, cur, rest_pose, max_speed=max_speed, watcher=None)
        else:
            move_smooth(robot, current, rest_pose, max_speed=max_speed, watcher=None)

        time.sleep(0.3)
        final_pose = read_pose(robot)
        max_err = max(abs(final_pose[j] - rest_pose[j]) for j in BODY_JOINTS)
        print(f"[R4] Final rest_pose max body error: {max_err:.2f} deg (limit {REST_TOLERANCE_DEG:.1f} deg)")

        if max_err <= REST_TOLERANCE_DEG:
            robot.bus.disable_torque()
            print("[R4 PASS] Returned to rest_pose; Torque_Enable set to 0 (OFF) on all 6 motors.")
            robot.bus.disconnect(disable_torque=False)
            return True

        print(
            "\n[R4 WARNING] Arm did NOT verify within rest_pose tolerance! "
            "Leaving Torque_Enable = 1 (ON) so the arm does not drop.\n"
            "Support the arm with your hand before cutting power!"
        )
        robot.bus.disconnect(disable_torque=False)
        return False
    except Exception as exc:
        print(
            f"\n[R4 WARNING] Exception during safe return ({exc}). "
            "Leaving Torque_Enable = 1 (ON) — support the arm before cutting power!"
        )
        try:
            robot.bus.disconnect(disable_torque=False)
        except Exception:
            pass
        return False


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["abort-test", "hello-world"], required=True)
    parser.add_argument("--port", default="auto", help="Serial port path or 'auto'")
    parser.add_argument("--robot-id", default=DEFAULT_ROBOT_ID)
    parser.add_argument("--snapshot", type=Path, default=DEFAULT_SNAPSHOT)
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION)
    parser.add_argument("--max-speed", type=float, default=MAX_SPEED_DEG_PER_SEC)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    if args.max_speed > 90.0:
        raise ValueError("[R5 FAIL] max_speed cannot exceed 90.0 deg/s")

    if args.port == "auto":
        if args.dry_run:
            try:
                port = autodetect_port()
            except RuntimeError:
                port = "auto (dry-run, no device connected)"
        else:
            port = autodetect_port()
    else:
        port = args.port
    bounds = load_calibration_bounds_deg(args.calibration)
    rest_pose = load_rest_pose_from_snapshot(args.snapshot)
    waypoints = plan_waypoints(args.mode, rest_pose)
    report = validate_plan(rest_pose, waypoints, bounds, args.max_speed)

    print(f"=== SO-101 Bring-Up Motion Plan ({args.mode}) ===")
    print(f"Port: {port} | Calibration: {args.calibration}")
    print(f"Rest pose: { {k: round(v, 2) for k, v in rest_pose.items()} }")
    print(json.dumps(report, indent=2))

    if args.dry_run:
        print("[R2 DRY-RUN PASS] Trajectory and R5 limits validated with zero hardware contact.")
        return 0

    print("\n[R6] Running read-only motor pre-flight (Torque OFF)...")
    preflight_motors_readonly(port, args.robot_id)

    cfg = SO101FollowerConfig(
        port=port,
        id=args.robot_id,
        use_degrees=True,
        disable_torque_on_disconnect=False,
    )
    robot = SO101Follower(cfg)
    watcher = AbortWatcher()
    travelled: list[dict[str, float]] = []

    print("\n[LIVE] Connecting and energizing torque. Type 'q' + Enter (or Ctrl-C) at any time to abort & unwind.")
    robot.connect(calibrate=False)
    try:
        live_rest = read_pose(robot)
        print(f"[LIVE] Measured live rest_pose: { {k: round(v, 2) for k, v in live_rest.items()} }")
        live_waypoints = plan_waypoints(args.mode, live_rest)
        validate_plan(live_rest, live_waypoints, bounds, args.max_speed)

        cur_pose = dict(live_rest)
        aborted = False
        for label, target, hold_sec in live_waypoints:
            print(f"[MOVE] {label} ...")
            cur_pose, aborted = move_smooth(
                robot, cur_pose, target, max_speed=args.max_speed, watcher=watcher, record_waypoints=travelled
            )
            if aborted:
                print(f"[R3 ABORT] Triggered via {watcher.reason} during '{label}'!")
                break
            t_end = time.time() + hold_sec
            while time.time() < t_end:
                if watcher.poll():
                    print(f"[R3 ABORT] Triggered via {watcher.reason} during hold after '{label}'!")
                    aborted = True
                    break
                time.sleep(0.05)
            if aborted:
                break

        ok = safe_return_and_disconnect(robot, live_rest, travelled, max_speed=args.max_speed)
        if aborted:
            print(f"[RESULT] Aborted cleanly ({watcher.reason}) and returned={ok}.")
            return 0 if ok else 2
        print(f"[RESULT] {args.mode} completed cleanly, rest_pose verified={ok}.")
        return 0 if ok else 2
    finally:
        watcher.restore()


if __name__ == "__main__":
    raise SystemExit(main())

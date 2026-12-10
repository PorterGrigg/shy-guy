"""Display Teensy planner paths with the project's Python VizScene viewer."""

from __future__ import annotations

import argparse
import bisect
import importlib.util
import math
from pathlib import Path
import queue
import threading
import time
from typing import Any

import numpy as np
import pyqtgraph.opengl as gl
import serial


DH_ROWS = (
    (math.pi / 2.0, 4.0, 0.0, math.pi / 2.0),
    (math.pi / 6.0, 0.0, 0.0, math.pi / 2.0),
    (0.0, 4.0, 0.0, math.pi / 2.0),
    (math.pi / 6.0, 0.0, 2.0, math.pi / 2.0),
)

PLANNER_STATUS_NAMES = {
    0: "NotRun",
    1: "Converged",
    2: "MaxIterations",
    3: "SingularSystem",
    4: "InvalidInput",
    5: "JointLimitViolation",
    6: "SelfCollisionUnresolved",
    7: "ObstacleCoincidence",
}

# Mirror ServoController.h so the viewer uses the same joint-space velocity
# profile as firmware. The robot's measured demo moves take about 3 seconds.
FIRMWARE_MAX_JOINT_SPEED_RAD_S = 0.785
FIRMWARE_MAX_JOINT_ACCEL_RAD_S2 = 1.571
ANIMATION_FPS = 60


class DHArm:
    """Minimal SerialArm-compatible DH model for the supplied VizScene."""

    def __init__(self) -> None:
        self.dh = np.asarray(DH_ROWS, dtype=float)
        self.n = len(DH_ROWS)
        self.jt = ["r"] * self.n
        self.base = np.eye(4)
        self.tip = np.eye(4)
        self.qlim = None
        self.reach = sum(math.hypot(row[1], row[2]) for row in DH_ROWS)

    @staticmethod
    def _dh_transform(row: tuple[float, ...], joint_angle: float) -> np.ndarray:
        theta = row[0] + joint_angle
        d, a, alpha = row[1], row[2], row[3]
        ct, st = math.cos(theta), math.sin(theta)
        ca, sa = math.cos(alpha), math.sin(alpha)
        return np.asarray(
            [
                [ct, -st * ca, st * sa, a * ct],
                [st, ct * ca, -ct * sa, a * st],
                [0.0, sa, ca, d],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=float,
        )

    def fk(
        self,
        q: Any,
        index: int | tuple[int, int] | list[int] | None = None,
        base: bool = False,
        tip: bool = False,
    ) -> np.ndarray:
        angles = np.asarray(q, dtype=float)
        if angles.shape != (self.n,):
            raise ValueError(f"Expected {self.n} joint angles, got {angles.shape}")

        if index is None:
            start_frame, end_frame = 0, self.n
        elif isinstance(index, int):
            start_frame, end_frame = 0, index
        else:
            start_frame, end_frame = int(index[0]), int(index[1])
        if not (0 <= start_frame <= end_frame <= self.n):
            raise ValueError(f"Invalid DH frame interval: {start_frame}:{end_frame}")

        transform = np.eye(4)
        if base and start_frame == 0:
            transform = self.base @ transform
        for joint in range(start_frame, end_frame):
            transform = transform @ self._dh_transform(DH_ROWS[joint], angles[joint])
        if tip and end_frame == self.n:
            transform = transform @ self.tip
        return transform


def load_viz_scene(project_root: Path):
    viewer_file = project_root / "previous code" / "visualization.py"
    spec = importlib.util.spec_from_file_location("project_visualization", viewer_file)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Could not load viewer module: {viewer_file}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.VizScene


class ReplayPort:
    """File-backed source for replay or paced, mock-live stream playback."""

    def __init__(
        self,
        path: Path,
        repeat: bool,
        repeat_delay: float,
        line_delay: float = 0.0,
    ) -> None:
        if not path.is_file():
            raise FileNotFoundError(f"Replay file not found: {path}")
        self.path = path
        self.repeat = repeat
        self.repeat_delay = repeat_delay
        self.line_delay = line_delay
        self.is_open = True
        self._stream = path.open("rb")

    def readline(self) -> bytes:
        if not self.is_open:
            return b""
        if self.line_delay > 0.0:
            time.sleep(self.line_delay)
            if not self.is_open:
                return b""
        line = self._stream.readline()
        if line or not self.repeat:
            if not line:
                self.close()
            return line

        self._stream.close()
        time.sleep(self.repeat_delay)
        if not self.is_open:
            return b""
        self._stream = self.path.open("rb")
        return self._stream.readline()

    def close(self) -> None:
        self.is_open = False
        if not self._stream.closed:
            self._stream.close()


def decode_path_stream(port: Any, completed: queue.Queue) -> None:
    pending: dict[str, Any] | None = None
    while port.is_open:
        try:
            raw = port.readline()
        except (serial.SerialException, OSError):
            return
        if not raw:
            continue

        try:
            fields = raw.decode("ascii", errors="ignore").strip().split(",")
            if fields[0] == "PATH_BEGIN":
                version = int(fields[1])
                if version == 1 and len(fields) == 11:
                    status = 1
                    values_start = 4
                elif version == 2 and len(fields) == 12:
                    status = int(fields[4])
                    values_start = 5
                else:
                    print(f"Ignoring unsupported or malformed path record version {version}.")
                    pending = None
                    continue
                pending = {
                    "scenario": int(fields[2]),
                    "count": int(fields[3]),
                    "status": status,
                    "goal_mm": tuple(float(value) for value in fields[values_start:values_start + 3]),
                    "obstacle_mm": tuple(float(value) for value in fields[values_start + 3:values_start + 6]),
                    "radius_mm": float(fields[values_start + 6]),
                    "waypoints": {},
                }
            elif fields[0] == "PATH_Q" and len(fields) == 6 and pending:
                index = int(fields[1])
                pending["waypoints"][index] = tuple(
                    float(value) for value in fields[2:6]
                )
            elif fields[0] == "PATH_END" and pending:
                count = pending["count"]
                waypoints = pending["waypoints"]
                if len(waypoints) == count and all(i in waypoints for i in range(count)):
                    pending["waypoints"] = [waypoints[i] for i in range(count)]
                    try:
                        completed.put_nowait(pending)
                    except queue.Full:
                        completed.get_nowait()
                        completed.put_nowait(pending)
                else:
                    print("Discarded incomplete path telemetry record.")
                pending = None
        except (ValueError, IndexError) as error:
            print(f"Ignored malformed path telemetry: {error}")


def joint_distance(q_a: tuple[float, ...], q_b: tuple[float, ...]) -> float:
    return max(abs(b - a) for a, b in zip(q_a, q_b))


def playback_profile(waypoints: list[tuple[float, ...]]):
    """Return cumulative path length and timing values matching firmware."""
    cumulative = [0.0]
    for previous, current in zip(waypoints, waypoints[1:]):
        cumulative.append(cumulative[-1] + joint_distance(previous, current))
    total_length = cumulative[-1]
    if total_length <= 1.0e-6:
        return cumulative, total_length, 0.0, 0.0, 0.0, 0.0, 0.0

    peak_speed = FIRMWARE_MAX_JOINT_SPEED_RAD_S
    accel_time = peak_speed / FIRMWARE_MAX_JOINT_ACCEL_RAD_S2
    accel_length = 0.5 * FIRMWARE_MAX_JOINT_ACCEL_RAD_S2 * accel_time**2
    if 2.0 * accel_length > total_length:
        peak_speed = math.sqrt(total_length * FIRMWARE_MAX_JOINT_ACCEL_RAD_S2)
        accel_time = peak_speed / FIRMWARE_MAX_JOINT_ACCEL_RAD_S2
        accel_length = 0.5 * total_length
    cruise_time = (total_length - 2.0 * accel_length) / peak_speed
    total_time = 2.0 * accel_time + cruise_time
    return (
        cumulative,
        total_length,
        peak_speed,
        accel_time,
        accel_length,
        cruise_time,
        total_time,
    )


def path_length_at_time(
    elapsed: float,
    total_length: float,
    peak_speed: float,
    accel_time: float,
    accel_length: float,
    cruise_time: float,
    total_time: float,
) -> float:
    if elapsed <= 0.0:
        return 0.0
    if elapsed >= total_time:
        return total_length
    if elapsed < accel_time:
        return 0.5 * FIRMWARE_MAX_JOINT_ACCEL_RAD_S2 * elapsed**2
    if elapsed < accel_time + cruise_time:
        return accel_length + peak_speed * (elapsed - accel_time)
    remaining = total_time - elapsed
    return total_length - 0.5 * FIRMWARE_MAX_JOINT_ACCEL_RAD_S2 * remaining**2


def pose_at_path_length(
    waypoints: list[tuple[float, ...]], cumulative: list[float], distance: float
) -> tuple[float, ...]:
    if len(waypoints) == 1:
        return waypoints[0]
    segment = min(len(waypoints) - 2, max(0, bisect.bisect_right(cumulative, distance) - 1))
    segment_length = cumulative[segment + 1] - cumulative[segment]
    if segment_length <= 1.0e-9:
        return waypoints[segment + 1]
    fraction = min(1.0, max(0.0, (distance - cumulative[segment]) / segment_length))
    return tuple(
        start + fraction * (end - start)
        for start, end in zip(waypoints[segment], waypoints[segment + 1])
    )


def show_path(
    scene,
    arm: DHArm,
    path_line,
    packet: dict[str, Any],
    frame_delay: float | None,
):
    if scene.markers:
        scene.remove_marker()
    if scene.obstacles:
        scene.remove_obstacle()
    if path_line is not None:
        scene.window.removeItem(path_line)

    goal = np.asarray(packet["goal_mm"], dtype=float) / 40.0
    obstacle = np.asarray(packet["obstacle_mm"], dtype=float) / 40.0
    radius = packet["radius_mm"] / 40.0
    scene.add_marker(goal, radius=0.3)
    scene.add_obstacle(obstacle, rad=radius)

    waypoints = packet["waypoints"]
    if not waypoints:
        print(f"Test {packet['scenario']} has no joint waypoints to animate.")
        return None

    endpoint_path = np.asarray([arm.fk(q)[:3, 3] for q in waypoints])
    converged = packet.get("status", 1) == 1
    path_line = gl.GLLinePlotItem(
        pos=endpoint_path,
        color=(0.1, 0.25, 0.9, 1.0) if converged else (1.0, 0.25, 0.1, 1.0),
        width=2,
        antialias=True,
        mode="line_strip",
    )
    scene.window.addItem(path_line)

    status = packet.get("status", 1)
    status_name = PLANNER_STATUS_NAMES.get(status, f"Unknown({status})")
    kind = "planned path" if converged else "attempted path (not converged; servos not commanded)"
    (
        cumulative,
        total_length,
        peak_speed,
        accel_time,
        accel_length,
        cruise_time,
        total_time,
    ) = playback_profile(waypoints)
    estimated_duration = (
        frame_delay * max(0, len(waypoints) - 1)
        if frame_delay is not None
        else total_time
    )
    print(
        f"Displaying Test {packet['scenario']} {kind}: {len(waypoints)} "
        f"waypoints; planner status={status_name}; goal={packet['goal_mm']} mm, "
        f"obstacle={packet['obstacle_mm']} mm, radius={packet['radius_mm']} mm; "
        f"animation duration={estimated_duration:.2f} s"
    )

    if frame_delay is not None:
        for q in waypoints:
            if not scene.window.isVisible():
                break
            scene.update(qs=q)
            scene.app.processEvents()
            time.sleep(frame_delay)
    elif total_time <= 1.0e-6:
        scene.update(qs=waypoints[-1])
        scene.app.processEvents()
    else:
        started = time.monotonic()
        frame = 0
        while scene.window.isVisible():
            elapsed = min(total_time, time.monotonic() - started)
            distance = path_length_at_time(
                elapsed,
                total_length,
                peak_speed,
                accel_time,
                accel_length,
                cruise_time,
                total_time,
            )
            scene.update(qs=pose_at_path_length(waypoints, cumulative, distance))
            scene.app.processEvents()
            if elapsed >= total_time:
                break
            frame += 1
            next_frame = started + frame / ANIMATION_FPS
            remaining = next_frame - time.monotonic()
            if remaining > 0.0:
                time.sleep(remaining)
    return path_line


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Animate paths from Teensy USB serial or an offline replay file."
    )
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="Teensy serial port, e.g. COM5")
    source.add_argument(
        "--mock-live",
        type=Path,
        help="Pace records from a file as a mock incoming stream, without a COM port",
    )
    source.add_argument(
        "--replay",
        type=Path,
        help="Read PATH_BEGIN/PATH_Q/PATH_END records from a CSV text file",
    )
    parser.add_argument(
        "--repeat", action="store_true", help="Repeat the replay file until the viewer closes"
    )
    parser.add_argument(
        "--replay-interval",
        type=float,
        default=1.0,
        help="Pause in seconds between replay loops (default: 1.0)",
    )
    parser.add_argument(
        "--mock-line-interval",
        type=float,
        default=0.02,
        help="Delay between mock incoming lines in seconds (default: 0.02)",
    )
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument(
        "--frame-delay",
        type=float,
        default=None,
        help="Optional legacy fixed delay per waypoint; by default match the firmware motion profile",
    )
    args = parser.parse_args()
    if args.frame_delay is not None and args.frame_delay < 0.0:
        parser.error("--frame-delay must be nonnegative")
    if args.replay_interval < 0.0:
        parser.error("--replay-interval must be nonnegative")
    if args.mock_line_interval < 0.0:
        parser.error("--mock-line-interval must be nonnegative")
    if args.repeat and args.replay is None and args.mock_live is None:
        parser.error("--repeat can only be used with --replay or --mock-live")

    try:
        if args.replay is not None:
            stream = ReplayPort(args.replay, args.repeat, args.replay_interval)
        elif args.mock_live is not None:
            stream = ReplayPort(
                args.mock_live,
                args.repeat,
                args.replay_interval,
                line_delay=args.mock_line_interval,
            )
        else:
            stream = serial.Serial(args.port, args.baud, timeout=0.2)
            stream.reset_input_buffer()
    except (serial.SerialException, OSError) as error:
        parser.error(str(error))

    project_root = Path(__file__).resolve().parents[2]
    VizScene = load_viz_scene(project_root)
    arm = DHArm()
    scene = VizScene()
    scene.add_arm(arm, q=np.zeros(arm.n), draw_frames=True)

    # A host-generated file can contain all four scenarios at once. Keep enough
    # parsed records queued to avoid dropping early scenarios during file replay.
    completed: queue.Queue = queue.Queue(maxsize=16)
    reader = threading.Thread(
        target=decode_path_stream, args=(stream, completed), daemon=True
    )
    reader.start()

    path_line = None
    try:
        if args.replay is not None:
            source_name = f"replay file {args.replay}"
        elif args.mock_live is not None:
            source_name = f"mock live stream from {args.mock_live}"
        else:
            source_name = f"serial port {args.port}"
        print(f"Reading path records from {source_name}. Close the viewer window to exit.")
        while scene.window.isVisible():
            scene.app.processEvents()
            try:
                packet = completed.get(timeout=0.02)
            except queue.Empty:
                continue
            path_line = show_path(scene, arm, path_line, packet, args.frame_delay)
    except KeyboardInterrupt:
        return 0
    finally:
        stream.close()
        if hasattr(scene, "close_viz"):
            scene.close_viz()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

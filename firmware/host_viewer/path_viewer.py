"""Display Teensy planner paths with the project's Python VizScene viewer."""

from __future__ import annotations

import argparse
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


def decode_path_stream(port: serial.Serial, completed: queue.Queue) -> None:
    pending: dict[str, Any] | None = None
    while port.is_open:
        try:
            raw = port.readline()
        except serial.SerialException:
            return
        if not raw:
            continue

        try:
            fields = raw.decode("ascii", errors="ignore").strip().split(",")
            if fields[0] == "PATH_BEGIN" and len(fields) == 11:
                version = int(fields[1])
                if version != 1:
                    print(f"Ignoring unsupported path protocol version {version}.")
                    pending = None
                    continue
                pending = {
                    "scenario": int(fields[2]),
                    "count": int(fields[3]),
                    "goal_mm": tuple(float(value) for value in fields[4:7]),
                    "obstacle_mm": tuple(float(value) for value in fields[7:10]),
                    "radius_mm": float(fields[10]),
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


def show_path(scene, arm: DHArm, path_line, packet: dict[str, Any], delay: float):
    if scene.markers:
        scene.remove_marker()
    if scene.obstacles:
        scene.remove_obstacle()
    if path_line is not None:
        scene.window.removeItem(path_line)

    goal = np.asarray(packet["goal_mm"], dtype=float) / 40.0
    obstacle = np.asarray(packet["obstacle_mm"], dtype=float) / 40.0
    radius = packet["radius_mm"] / 40.0
    scene.add_marker(goal, radius=0.1)
    scene.add_obstacle(obstacle, rad=radius)

    waypoints = packet["waypoints"]
    endpoint_path = np.asarray([arm.fk(q)[:3, 3] for q in waypoints])
    path_line = gl.GLLinePlotItem(
        pos=endpoint_path,
        color=(0.1, 0.25, 0.9, 1.0),
        width=2,
        antialias=True,
        mode="line_strip",
    )
    scene.window.addItem(path_line)

    print(
        f"Displaying Test {packet['scenario']}: {len(waypoints)} waypoints; "
        f"goal={packet['goal_mm']} mm, obstacle={packet['obstacle_mm']} mm, "
        f"radius={packet['radius_mm']} mm"
    )
    for q in waypoints:
        if not scene.window.isVisible():
            break
        scene.update(qs=q)
        time.sleep(delay)
    return path_line


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Animate paths streamed from the Teensy over USB serial."
    )
    parser.add_argument("--port", required=True, help="Teensy serial port, e.g. COM5")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--frame-delay", type=float, default=0.02)
    args = parser.parse_args()
    if args.frame_delay < 0.0:
        parser.error("--frame-delay must be nonnegative")

    project_root = Path(__file__).resolve().parents[2]
    VizScene = load_viz_scene(project_root)
    arm = DHArm()
    scene = VizScene()
    scene.add_arm(arm, q=np.zeros(arm.n), draw_frames=True)

    completed: queue.Queue = queue.Queue(maxsize=2)
    port = serial.Serial(args.port, args.baud, timeout=0.2)
    port.reset_input_buffer()
    reader = threading.Thread(
        target=decode_path_stream, args=(port, completed), daemon=True
    )
    reader.start()

    path_line = None
    try:
        print("Waiting for a PATH_BEGIN record. Close the viewer window to exit.")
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
        port.close()
        if hasattr(scene, "close_viz"):
            scene.close_viz()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

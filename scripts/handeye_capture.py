"""Views of a ChArUco board from the glove camera on the flange, the arm guided by hand. Moves nothing.

    pixi run -e jazzy python scripts/crisp_session.py --switch free_drive_controller   # GUIDED
    pixi run -e jazzy python scripts/handeye_capture.py --out ~/yubi_calib/handeye_glove_$(date +%F)

The cell is at GUIDED, the board fixed on the table. Per view: guide the arm until the camera sees
the board, let go, press Enter. Once the joints are still, the sharpest of three fresh frames of
/yubi_glove/image/compressed is saved as NNN.png, with the joints in NNN.json. `q` ends. The
directory is the input of deploy's robot/scripts/handeye.py solve: manifest.json, robot.urdf from
/lbr/robot_description, NNN.png and NNN.json. Its result in lbr_link_ee is the `flange` block.
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from kuka_crisp import GUIDED, JOINTS, NS, STATES, cell_state, controller_states
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import String

IMAGE_TOPIC = "/yubi_glove/image/compressed"
STILL_RAD_S = 0.01
STILL_S = 0.5
STILL_TIMEOUT_S = 10.0
FRAMES = 3


class Feeds:
    """The newest joints and camera frames, kept by a spinning thread."""

    def __init__(self, node: Node) -> None:
        self.lock = threading.Lock()
        self.joints: deque[tuple[float, np.ndarray, np.ndarray]] = deque(maxlen=1000)
        self.frames: deque[tuple[float, bytes]] = deque(maxlen=10)
        node.create_subscription(
            JointState, f"{NS}/joint_states", self.on_joints, qos_profile_sensor_data
        )
        node.create_subscription(CompressedImage, IMAGE_TOPIC, self.on_image, 10)

    def on_joints(self, message: JointState) -> None:
        position = dict(zip(message.name, message.position))
        velocity = dict(zip(message.name, message.velocity))
        if not set(JOINTS) <= position.keys() & velocity.keys():
            return
        q = np.array([position[joint] for joint in JOINTS])
        dq = np.array([velocity[joint] for joint in JOINTS])
        with self.lock:
            self.joints.append((time.monotonic(), q, dq))

    def on_image(self, message: CompressedImage) -> None:
        with self.lock:
            self.frames.append((time.monotonic(), bytes(message.data)))

    def still_joints(self) -> np.ndarray | None:
        """The mean joints over STILL_S in which no joint moved faster than STILL_RAD_S."""
        end = time.monotonic() + STILL_TIMEOUT_S
        while time.monotonic() < end:
            time.sleep(0.05)
            now = time.monotonic()
            with self.lock:
                window = [(t, q, dq) for t, q, dq in self.joints if t > now - STILL_S]
                covered = bool(self.joints) and self.joints[0][0] <= now - STILL_S
            if covered and window and all(np.max(np.abs(dq)) < STILL_RAD_S for _, _, dq in window):
                return np.mean([q for _, q, _ in window], axis=0)
        return None

    def latest_q(self) -> np.ndarray:
        with self.lock:
            return self.joints[-1][1]

    def frames_after(self, start: float, timeout_s: float = 5.0) -> list[np.ndarray]:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            with self.lock:
                fresh = [data for t, data in self.frames if t > start]
            if len(fresh) >= FRAMES:
                return [
                    cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                    for data in fresh[:FRAMES]
                ]
            time.sleep(0.02)
        raise RuntimeError(f"fewer than {FRAMES} frames on {IMAGE_TOPIC} in {timeout_s:g} s")


def robot_description(node: Node) -> str:
    heard: list[str] = []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscription = node.create_subscription(
        String, f"{NS}/robot_description", lambda message: heard.append(message.data), latched
    )
    deadline = time.monotonic() + 10.0
    while not heard and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(subscription)
    if not heard:
        raise RuntimeError(f"no {NS}/robot_description within 10 s: is the stack up?")
    return heard[0]


def sharpness(image: np.ndarray) -> float:
    return float(cv2.Laplacian(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var())


def charuco_detector(board: dict) -> cv2.aruco.CharucoDetector:
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, board["dictionary"]))
    charuco = cv2.aruco.CharucoBoard(
        (board["cols"], board["rows"]), board["square_m"], board["marker_m"], dictionary
    )
    charuco.setLegacyPattern(board["legacy"])
    return cv2.aruco.CharucoDetector(charuco)


def corners(detector: cv2.aruco.CharucoDetector, image: np.ndarray) -> int:
    _, ids, _, _ = detector.detectBoard(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
    return 0 if ids is None else len(ids)


def capture(feeds: Feeds, detector, out: Path, name: str) -> bool:
    q = feeds.still_joints()
    if q is None:
        print(f"  not still for {STILL_S:g} s within {STILL_TIMEOUT_S:g} s: not saved")
        return False
    frames = feeds.frames_after(time.monotonic())
    drift_deg = float(np.degrees(np.max(np.abs(feeds.latest_q() - q))))
    best = max(frames, key=sharpness)
    found = corners(detector, best)
    cv2.imwrite(str(out / f"{name}.png"), best)
    meta = {
        "q": q.tolist(),
        "q_drift_deg": drift_deg,
        "corners": found,
        "sharpness": sharpness(best),
        "time": time.time(),
    }
    (out / f"{name}.json").write_text(json.dumps(meta, indent=1))
    skipped = " (under 8: the solve skips it)" if found < 8 else ""
    print(f"  {name}: {found} corners{skipped}, joints moved {drift_deg:.3f} deg over the frames")
    return True


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--board-cols", type=int, default=5)
    parser.add_argument("--board-rows", type=int, default=7)
    parser.add_argument("--board-square", type=float, default=0.030, help="m")
    parser.add_argument("--board-marker", type=float, default=0.0225, help="m")
    parser.add_argument("--board-dict", default="DICT_4X4_50")
    args = parser.parse_args()
    board = {
        "cols": args.board_cols,
        "rows": args.board_rows,
        "square_m": args.board_square,
        "marker_m": args.board_marker,
        "dictionary": args.board_dict,
        "legacy": False,
    }
    detector = charuco_detector(board)
    out = args.out.expanduser()

    rclpy.init()
    node = rclpy.create_node("handeye_capture")
    count = 0
    try:
        state = cell_state(controller_states(node))
        if state != STATES[GUIDED]:
            print(f"refusing: the cell is {state}. crisp_session.py --switch {GUIDED} first.")
            return 1
        description = robot_description(node)
        feeds = Feeds(node)
        threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
        first = feeds.frames_after(time.monotonic(), timeout_s=10.0)[0]

        out.mkdir(parents=True, exist_ok=True)
        (out / "robot.urdf").write_text(description)
        height, width = first.shape[:2]
        manifest = {
            "date": time.strftime("%Y-%m-%d"),
            "board": board,
            "width": width,
            "height": height,
            "image_topic": IMAGE_TOPIC,
            "urdf": f"robot.urdf ({NS}/robot_description)",
        }
        (out / "manifest.json").write_text(json.dumps(manifest, indent=1))

        count = len(list(out.glob("[0-9][0-9][0-9].json")))
        if count:
            print(f"{count} views already in {out}: the board must not have moved since")
        while input(f"view {count:03d}: guide the arm, let go, Enter (q ends): ").strip() != "q":
            if capture(feeds, detector, out, f"{count:03d}"):
                count += 1
    except KeyboardInterrupt:
        print()
    except RuntimeError as why:
        print(why)
        return 1
    finally:
        rclpy.try_shutdown()
        node.destroy_node()

    print(f"{count} views in {out}. Solve on any machine with deploy checked out:")
    print(f"  uv run <deploy>/robot/scripts/handeye.py solve {out} --out FILE")
    print("It also writes result.yaml there. The camera in lbr_link_ee is its `flange` block; this")
    print("URDF has no lbr_yubi_root, so the top-level pose and vs_cad are not of this camera.")
    return 0


if __name__ == "__main__":
    sys.exit(main())

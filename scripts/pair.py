"""Print the state of the two arms of a pair; --start and --stop begin and end the teleoperation.

    python scripts/pair.py                  # prints only
    python scripts/pair.py --start          # MOVES THE FOLLOWER to the leader's joints -> teleop
    python scripts/pair.py --home --start   # MOVES BOTH ARMS: as --start, over the leader's home
    python scripts/pair.py --stop           # both arms to REST, held where they stand

In teleop the leader is in free drive and the follower in joint_follow_controller. To start, the
leader is held at REST, the follower goes to the leader's joints at 10 deg/s and then mirrors it, the
leader goes home with --home, and last the leader is let go. Ctrl-C stops both arms at REST.
"""

from __future__ import annotations

import argparse
import signal
import sys
import time

import numpy as np
import rclpy
from crisp_session import joint_positions, one_message
from kuka_crisp import (
    FOLLOWING,
    HOME_DEGREES,
    HOME_TOLERANCE_DEG,
    REST,
    controller_states,
    free_drive,
    full_state,
    home,
    safe_switch,
)
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray

# joint_follow_controller's align_speed is 0.17 rad/s.
ALIGN_SPEED_DEG_S = 9.7
ALIGN_MARGIN_S = 5.0


def show(leader: Node, follower: Node) -> None:
    joints = {}
    for node in (leader, follower):
        arm = node.get_namespace().strip("/")
        joints[arm] = joint_positions(node)
        print(f"{arm:<9}{np.array2string(joints[arm], precision=1, suppress_small=True)} deg  "
              f"{full_state(node, controller_states(node))}")  # fmt: skip
    apart = np.max(np.abs(joints["leader"] - joints["follower"]))
    print(f"farthest joint {apart:.1f} deg apart")


def follow(leader: Node, follower: Node) -> None:
    """MOVES THE FOLLOWER to the leader's joints, where it then mirrors the leader."""
    apart = np.max(np.abs(joint_positions(leader) - joint_positions(follower)))
    print(f"the follower goes {apart:.1f} deg to the leader's joints ...", flush=True)
    safe_switch(follower, FOLLOWING)
    deadline = time.monotonic() + apart / ALIGN_SPEED_DEG_S + ALIGN_MARGIN_S
    while time.monotonic() < deadline:
        aligned, stale, *_ = one_message(follower, Float64MultiArray, f"{FOLLOWING}/state").data
        if aligned and not stale:
            return
        time.sleep(0.1)
    raise RuntimeError("the follower did not get to the leader's joints")


def start(leader: Node, follower: Node, with_home: bool) -> None:
    safe_switch(leader, REST)
    follow(leader, follower)
    if with_home:
        print("both arms go home ...", flush=True)
        error = np.max(np.abs(home(leader, HOME_DEGREES)))
        if error > HOME_TOLERANCE_DEG:
            raise RuntimeError(f"the leader is {error:.1f} deg from its home")
        follow(leader, follower)
    free_drive(leader)


def stop(leader: Node, follower: Node) -> None:
    for node in (leader, follower):
        try:
            safe_switch(node, REST)
        except RuntimeError as why:
            print(f"{node.get_namespace()}: {why}")


def run(leader: Node, follower: Node, args: argparse.Namespace) -> int:
    if args.stop:
        stop(leader, follower)
    if args.start:
        # Nothing moves unless both arms answer.
        show(leader, follower)
        try:
            start(leader, follower, args.home)
        except (RuntimeError, KeyboardInterrupt) as why:
            stop(leader, follower)
            print("stopped, both arms at REST" if isinstance(why, KeyboardInterrupt) else why)
            return 1
    show(leader, follower)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--start", action="store_true", help="MOVES THE FOLLOWER, then teleop")
    parser.add_argument("--home", action="store_true", help="with --start: MOVES BOTH ARMS home")
    parser.add_argument("--stop", action="store_true", help="both arms to REST")
    args = parser.parse_args()
    if args.start and args.stop or args.home and not args.start:
        parser.error("--start, --home --start, or --stop.")

    # rclpy's own handler would end the context that stops the arms. A background job of a shell
    # script starts with SIGINT ignored.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    leader = rclpy.create_node("pair", namespace="/leader")
    follower = rclpy.create_node("pair", namespace="/follower")
    try:
        return run(leader, follower, args)
    except (RuntimeError, ValueError) as why:
        print(f"\n{why}")
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        leader.destroy_node()
        follower.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())

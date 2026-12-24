#!/usr/bin/env python3
"""Standalone experimental ROS 2 wrapper node around production VelocityGuardNode.

Does NOT modify any production file: imports VelocityGuardNode directly and swaps
self.guard to InstrumentedNormalizedGuard with requested (w1, w2, w3) while keeping
100% of production topics, QoS, 20 Hz steady timer, scan/odom handlers, safety
gates, and watchdog/collision_monitor chain identical.
"""

import argparse
import os
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import Twist

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

from person_tracking.velocity_guard_node import VelocityGuardNode  # noqa: E402
from real_eval_core import InstrumentedNormalizedGuard  # noqa: E402


class ExperimentalNormalizedVelocityGuardNode(VelocityGuardNode):
    def __init__(self, weights):
        super().__init__()
        self.guard = InstrumentedNormalizedGuard(
            limits=self.guard.limits,
            weights=weights,
            use_legacy_cost=False,
        )
        self.get_logger().info(
            f"[EXPERIMENTAL] Normalized cost active: weights={weights}, "
            f"limits=({self.guard.limits.max_linear_x}, {self.guard.limits.max_linear_y}, {self.guard.limits.max_angular_z}), "
            f"allow_lateral_y={self.guard.limits.allow_lateral_y}, pred={self.guard.limits.predictive_fov_enabled}"
        )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--w1", type=float, required=True)
    ap.add_argument("--w2", type=float, required=True)
    ap.add_argument("--w3", type=float, required=True)
    known, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = None
    try:
        node = ExperimentalNormalizedVelocityGuardNode(weights=(known.w1, known.w2, known.w3))

        def _sig_handler(sig, frame):
            if node is not None:
                try:
                    z = Twist()
                    for _ in range(5):
                        node.pub_cmd_guarded.publish(z)
                        time.sleep(0.01)
                except Exception:
                    pass
            sys.exit(0)

        signal.signal(signal.SIGTERM, _sig_handler)
        signal.signal(signal.SIGINT, _sig_handler)
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if node is not None:
            try:
                z = Twist()
                for _ in range(5):
                    node.pub_cmd_guarded.publish(z)
                    time.sleep(0.01)
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

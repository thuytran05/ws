#!/usr/bin/env python3
"""Independent experimental VelocityGuardNode wrapper for reactive deadband evaluation
and direct Gazebo comparison against PRED_OFF, PRED_LEGACY, and PRED_NEW on 22_10_c7.

Zero modifications to production files.
"""

import argparse
import json
import os
import signal
import sys
import time
from typing import Dict, Tuple

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
REAL_EVAL_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_real_profile_eval"))
for _d in (THIS_DIR, REAL_EVAL_DIR):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from person_tracking.velocity_guard import VelocityGuard  # noqa: E402
from person_tracking.velocity_guard_node import VelocityGuardNode  # noqa: E402
from real_eval_core import InstrumentedNormalizedGuard  # noqa: E402
from reactive_guard_core import ReactiveVelocityGuard  # noqa: E402


class ExperimentalReactiveGuardNode(VelocityGuardNode):
    def __init__(
        self,
        mode: str,
        trim_law: str,
        deadband_offset: float,
        trim_kp: float,
        trim_angular_max: float,
        near_edge_threshold: float,
        near_edge_linear_scale: float,
        weights: Tuple[float, float, float] = (0.15, 0.50, 0.35),
    ):
        super().__init__()
        self.eval_mode = mode
        self.trim_law = trim_law
        lim = self.guard.limits
        lim.deadband_offset = float(deadband_offset)
        lim.trim_kp = float(trim_kp)
        lim.trim_angular_max = float(trim_angular_max)
        lim.near_edge_threshold = float(near_edge_threshold)
        lim.near_edge_linear_scale = float(near_edge_linear_scale)

        if mode == "reactive":
            lim.predictive_fov_enabled = False
            self.guard = ReactiveVelocityGuard(limits=lim, trim_law=trim_law)
        elif mode == "pred_off":
            lim.predictive_fov_enabled = False
            self.guard = ReactiveVelocityGuard(limits=lim, trim_law="step")
        elif mode == "pred_legacy":
            lim.predictive_fov_enabled = True
            self.guard = InstrumentedNormalizedGuard(
                limits=lim,
                weights=(0.43478260869565216, 0.43478260869565216, 0.13043478260869565),
                use_legacy_cost=True,
            )
        elif mode == "pred_new":
            lim.predictive_fov_enabled = True
            self.guard = InstrumentedNormalizedGuard(
                limits=lim,
                weights=weights,
                use_legacy_cost=False,
            )
        else:
            raise ValueError(f"Unsupported mode: {mode}")

        self.get_logger().info(
            f"[REACTIVE_EVAL_GUARD] mode={mode} law={trim_law} "
            f"b={lim.deadband_offset} kp={lim.trim_kp} tmax={lim.trim_angular_max} "
            f"ne_th={lim.near_edge_threshold} ne_sc={lim.near_edge_linear_scale} "
            f"pred={lim.predictive_fov_enabled} limits=({lim.max_linear_x},{lim.max_linear_y},{lim.max_angular_z})"
        )

    def _on_control_tick(self):
        t0 = time.perf_counter()
        now_mono = time.monotonic()
        if hasattr(self.guard, "last_eval_debug"):
            self.guard.last_eval_debug = {}
        vx, vy, wz, reason = self.guard.process_velocity(now_mono=now_mono)
        compute_ms = (time.perf_counter() - t0) * 1000.0

        out_msg = Twist()
        out_msg.linear.x = float(vx)
        out_msg.linear.y = float(vy)
        out_msg.linear.z = 0.0
        out_msg.angular.x = 0.0
        out_msg.angular.y = 0.0
        out_msg.angular.z = float(wz)

        resume_ready, resume_block_reason = self.guard.evaluate_resume_readiness(now_mono=now_mono)
        self.pub_cmd_guarded.publish(out_msg)

        payload: Dict = {
            "mode": self.eval_mode,
            "trim_law": self.trim_law,
            "reason_code": reason,
            "gate_open": bool(self.guard.is_gate_open),
            "resume_ready": bool(resume_ready),
            "resume_block_reason": resume_block_reason,
            "compute_ms": round(compute_ms, 4),
            "vx_out": round(float(vx), 4),
            "vy_out": round(float(vy), 4),
            "wz_out": round(float(wz), 4),
        }
        rdbg = getattr(self.guard, "last_reactive_debug", None)
        if isinstance(rdbg, dict) and rdbg:
            payload["reactive_debug"] = {
                "offset": round(float(rdbg.get("offset", 0.0)), 4),
                "delta_omega": round(float(rdbg.get("delta_omega", 0.0)), 4),
                "omega_nav_in": round(float(rdbg.get("omega_nav_in", 0.0)), 4),
                "omega_out": round(float(rdbg.get("omega_out", 0.0)), 4),
                "near_edge_obs": bool(rdbg.get("near_edge_obs", False)),
                "near_edge_off": bool(rdbg.get("near_edge_off", False)),
                "near_edge_eff": bool(rdbg.get("near_edge_eff", False)),
                "nav_opposing_trim": bool(rdbg.get("nav_opposing_trim", False)),
                "nav_cancelled": bool(rdbg.get("nav_cancelled", False)),
                "nav_reversed": bool(rdbg.get("nav_reversed", False)),
            }
        self.pub_guard_status.publish(String(data=json.dumps(payload)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["reactive", "pred_off", "pred_legacy", "pred_new"], default="reactive")
    ap.add_argument("--trim-law", choices=["step", "continuous"], default="continuous")
    ap.add_argument("--deadband", type=float, default=0.30)
    ap.add_argument("--trim-kp", type=float, default=0.35)
    ap.add_argument("--trim-angular-max", type=float, default=0.20)
    ap.add_argument("--near-edge-threshold", type=float, default=0.70)
    ap.add_argument("--near-edge-linear-scale", type=float, default=0.50)
    ap.add_argument("--w1", type=float, default=0.15)
    ap.add_argument("--w2", type=float, default=0.50)
    ap.add_argument("--w3", type=float, default=0.35)
    known, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = None
    try:
        node = ExperimentalReactiveGuardNode(
            mode=known.mode,
            trim_law=known.trim_law,
            deadband_offset=known.deadband,
            trim_kp=known.trim_kp,
            trim_angular_max=known.trim_angular_max,
            near_edge_threshold=known.near_edge_threshold,
            near_edge_linear_scale=known.near_edge_linear_scale,
            weights=(known.w1, known.w2, known.w3),
        )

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

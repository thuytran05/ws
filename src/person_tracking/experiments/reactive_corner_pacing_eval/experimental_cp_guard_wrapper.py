#!/usr/bin/env python3
"""Independent experimental VelocityGuardNode wrapper for RX_B40_KP050_TM15 + Corner Pacing
(and baselines on new independent slow-turn holdout routes). Zero production edits."""

import argparse
import json
import os
import signal
import sys
import time
from typing import Dict

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
REAL_EVAL_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_real_profile_eval"))
for _d in (THIS_DIR, REAL_EVAL_DIR):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from person_tracking.velocity_guard_node import VelocityGuardNode  # noqa: E402
from real_eval_core import InstrumentedNormalizedGuard  # noqa: E402
from reactive_corner_pacing_guard import ReactiveCornerPacingGuard  # noqa: E402


class ExperimentalCornerPacingGuardNode(VelocityGuardNode):
    def __init__(self, args):
        super().__init__()
        self.eval_mode = args.mode
        lim = self.guard.limits
        if args.mode == "reactive_cp":
            lim.predictive_fov_enabled = False
            lim.deadband_offset = 0.40
            lim.trim_kp = 0.50
            lim.trim_angular_max = 0.15
            lim.near_edge_threshold = 0.70
            lim.near_edge_linear_scale = 0.50
            self.guard = ReactiveCornerPacingGuard(
                limits=lim,
                pacing_mode=args.pacing_mode,
                d_start=args.d_start,
                d_ramp_span=args.d_ramp_span,
                w_thresh=args.w_thresh,
                w_ramp_span=args.w_ramp_span,
                min_scale=args.min_scale,
            )
        elif args.mode == "pred_new":
            lim.predictive_fov_enabled = True
            lim.deadband_offset = 0.08
            lim.trim_kp = 0.35
            lim.trim_angular_max = 0.20
            lim.near_edge_threshold = 0.70
            lim.near_edge_linear_scale = 0.50
            self.guard = InstrumentedNormalizedGuard(
                limits=lim, weights=(0.15, 0.50, 0.35), use_legacy_cost=False
            )
        else:
            raise ValueError(f"Unsupported mode: {args.mode}")

        self.get_logger().info(
            f"[CP_EVAL_GUARD] mode={args.mode} pacing={args.pacing_mode} "
            f"d_start={args.d_start} d_span={args.d_ramp_span} w_th={args.w_thresh} "
            f"w_span={args.w_ramp_span} min_sc={args.min_scale} pred={lim.predictive_fov_enabled}"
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
        out_msg.angular.z = float(wz)

        resume_ready, resume_block_reason = self.guard.evaluate_resume_readiness(now_mono=now_mono)
        self.pub_cmd_guarded.publish(out_msg)

        payload: Dict = {
            "mode": self.eval_mode,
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
            payload["reactive_debug"] = rdbg
        self.pub_guard_status.publish(String(data=json.dumps(payload)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["reactive_cp", "pred_new"], default="reactive_cp")
    ap.add_argument("--pacing-mode", choices=["none", "existing", "continuous"], default="existing")
    ap.add_argument("--d-start", type=float, default=1.65)
    ap.add_argument("--d-ramp-span", type=float, default=0.60)
    ap.add_argument("--w-thresh", type=float, default=0.10)
    ap.add_argument("--w-ramp-span", type=float, default=0.10)
    ap.add_argument("--min-scale", type=float, default=0.25)
    known, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = None
    try:
        node = ExperimentalCornerPacingGuardNode(known)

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
                node.destroy_node()
            except Exception:
                pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

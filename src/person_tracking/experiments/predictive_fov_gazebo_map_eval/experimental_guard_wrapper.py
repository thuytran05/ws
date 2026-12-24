#!/usr/bin/env python3
"""Independent experimental wrapper around production VelocityGuardNode for
22_10_c7 Gazebo evaluation (ZERO modifications to production source code).

Supports 4 modes on the exact same real-robot limits (0.30/0.20/0.20, Omni):
  - pred_off          : predictive_fov_enabled=False (production legacy trim/conflict logic)
  - pred_legacy       : predictive_fov_enabled=True, production J_old cost
  - pred_new          : predictive_fov_enabled=True, normalized J = 0.15*J1 + 0.50*J2 + 0.35*J3
  - pred_current_only : Section 9 ablation — SAME candidate set & normalized cost (0.15,0.50,0.35),
                        but replaces 4-step 0.8s future rollout + passenger velocity prediction
                        with a single current-cycle step (t=0.05s, pvx=pvy=0) to isolate
                        future prediction benefit vs candidate selection.
"""

import argparse
import json
import math
import os
import signal
import sys
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_REAL_EVAL_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_real_profile_eval"))
if _REAL_EVAL_DIR not in sys.path:
    sys.path.insert(0, _REAL_EVAL_DIR)

from person_tracking.velocity_guard import GuardLimits, VelocityGuard  # noqa: E402
from person_tracking.velocity_guard_node import VelocityGuardNode  # noqa: E402
from real_eval_core import (  # noqa: E402
    InstrumentedNormalizedGuard,
    J3_DENOM,
    RECOVERY_FOV_LIMIT,
)


class CurrentStateOnlyCandidateGuard(InstrumentedNormalizedGuard):
    """Section 9 ablation guard: identical candidate set, FOV bounds (0.88/0.95/0.015),
    soft zone (0.55), distance scaling, and normalized cost (0.15, 0.50, 0.35),
    but replaces 0.8s 4-step future rollout & passenger velocity extrapolation with
    a single immediate control-step evaluation (t=0.05s, pvx=0, pvy=0)."""

    def _select_predictive_twist(
        self, v_x_allowed: float, angular_z_in: float, depth: float, offset: float, v_y_allowed: float = 0.0
    ) -> Tuple[float, float, float, float, str]:
        tan_half = math.tan(math.radians(self.limits.camera_hfov_deg / 2.0))
        x0 = self.limits.camera_x_offset - depth
        y0 = depth * offset * tan_half
        # Disable passenger velocity extrapolation (current-state only)
        pvx, pvy = 0.0, 0.0

        omega_max = self.limits.max_angular_z
        w_nav = max(-omega_max, min(omega_max, angular_z_in))
        w_trim = 0.0
        if abs(offset) > self.limits.deadband_offset:
            w_trim = max(-self.limits.trim_angular_max, min(self.limits.trim_angular_max, -self.limits.trim_kp * offset))
        w_assist = max(-omega_max, min(omega_max, w_nav + w_trim))

        w_options: List[Tuple[str, float]] = [("w_nav", w_nav)]
        if abs(w_nav) > 0.04:
            w_options.extend([("0.5_w_nav", 0.5 * w_nav), ("0.25_w_nav", 0.25 * w_nav), ("0.0", 0.0)])
        if abs(w_nav) <= 0.12 or (w_assist * w_nav >= 0.0):
            if abs(w_assist - w_nav) > 0.01:
                w_options.append(("w_assist", w_assist))

        vy_options = [v_y_allowed, 0.0] if abs(v_y_allowed) > 1e-4 else [0.0]
        candidates = []
        for sv in (1.0, 0.65, 0.35, 0.15):
            vc = v_x_allowed * sv
            if vc > 1e-4:
                for vyc in vy_options:
                    for w_tag, wc in w_options:
                        candidates.append((vc, vyc, wc, sv, w_tag))
        if abs(w_nav) > 0.02:
            candidates.append((0.0, 0.0, w_nav, 0.0, "inplace_w_nav"))
        candidates.append((0.0, 0.0, 0.0, 0.0, "stop"))

        # Single immediate control-step evaluation (dt=0.05s, no 0.8s lookahead)
        dt = 0.05
        best_moving = None
        best_moving_cost = float("inf")
        best_any_offset = abs(offset)
        valid_records = []
        curr_abs_off = abs(offset)
        in_outer_band = curr_abs_off > self.limits.predictive_fov_limit
        denom_v = max(v_x_allowed, 1e-4)
        denom_w = 2.0 * omega_max

        for vc, vyc, wc, sv, w_tag in candidates:
            if vc == 0.0 and vyc == 0.0 and wc == 0.0:
                continue
            rx = vc * dt
            ry = vyc * dt
            rth = wc * dt
            px = x0 + pvx * dt
            py = y0 + pvy * dt
            dx, dy = px - rx, py - ry
            xb = dx * math.cos(rth) + dy * math.sin(rth)
            yb = -dx * math.sin(rth) + dy * math.cos(rth)
            z_pred = -(xb - self.limits.camera_x_offset)
            valid = True
            if z_pred <= 0.40:
                valid = False
                off_pred = 2.0
            else:
                off_pred = abs((yb / z_pred) / tan_half)
                if in_outer_band:
                    # Proportionally scaled improvement requirement for 0.05s step
                    if off_pred >= RECOVERY_FOV_LIMIT or off_pred >= curr_abs_off - 0.0005:
                        valid = False
                elif off_pred > self.limits.predictive_fov_limit:
                    valid = False

            if valid:
                r_val = (vc / denom_v) if (vc > 0.0 and v_x_allowed > 1e-4) else 0.0
                j1 = 1.0 - r_val
                j2 = abs(wc - w_nav) / denom_w
                j3 = max(0.0, off_pred - self.limits.predictive_fov_soft_zone) / J3_DENOM
                cost = self.w1 * j1 + self.w2 * j2 + self.w3 * j3
                rec = {
                    "vc": vc, "vyc": vyc, "wc": wc, "sv": sv, "w_tag": w_tag,
                    "max_off": off_pred, "j1": j1, "j2": j2, "j3": j3, "cost": cost,
                }
                valid_records.append(rec)
                if cost < best_moving_cost:
                    best_moving_cost = cost
                    best_moving = rec
            best_any_offset = min(best_any_offset, off_pred)

        self.last_eval_debug = {
            "num_candidates": len(candidates) - 1,
            "num_valid": len(valid_records),
            "valid_records": valid_records,
            "w_nav": w_nav,
            "v_x_allowed": v_x_allowed,
            "v_y_allowed": v_y_allowed,
            "in_outer_band": in_outer_band,
            "depth": depth,
            "offset": offset,
        }
        if best_moving is not None:
            self.last_eval_debug["selected"] = best_moving
            reason = "ESCORT_PREDICTIVE_PASS" if abs(best_moving["vc"] - v_x_allowed) < 1e-3 else "ESCORT_PREDICTIVE_SLOW"
            return best_moving["vc"], best_moving["vyc"], best_moving["wc"], best_moving["max_off"], reason

        self.last_eval_debug["selected"] = None
        return 0.0, 0.0, 0.0, best_any_offset, "ESCORT_PREDICTIVE_FOV_WAIT"


class ExperimentalEvalGuardNode(VelocityGuardNode):
    """Subclasses production VelocityGuardNode to add mode selection and candidate-level
    status telemetry without modifying any production file."""

    def __init__(self, mode: str, weights: Tuple[float, float, float]):
        super().__init__()
        self.eval_mode = mode
        lim = self.guard.limits
        if mode == "pred_off":
            lim.predictive_fov_enabled = False
            self.guard = VelocityGuard(limits=lim)
        elif mode == "pred_legacy":
            lim.predictive_fov_enabled = True
            self.guard = InstrumentedNormalizedGuard(limits=lim, weights=(0.43478260869565216, 0.43478260869565216, 0.13043478260869565), use_legacy_cost=True)
        elif mode == "pred_new":
            lim.predictive_fov_enabled = True
            self.guard = InstrumentedNormalizedGuard(limits=lim, weights=weights, use_legacy_cost=False)
        elif mode == "pred_current_only":
            lim.predictive_fov_enabled = True
            self.guard = CurrentStateOnlyCandidateGuard(limits=lim, weights=weights, use_legacy_cost=False)
        else:
            raise ValueError(f"Unsupported mode: {mode}")

        self.get_logger().info(
            f"[EVAL_GUARD] mode={mode}, weights={weights}, pred={lim.predictive_fov_enabled}, "
            f"limits=({lim.max_linear_x}, {lim.max_linear_y}, {lim.max_angular_z}), omni={lim.allow_lateral_y}"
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
            "resume_dist_m": float(self.guard.limits.resume_dist),
            "compute_ms": round(compute_ms, 4),
            "predicted_max_offset": round(self.guard.last_predicted_max_offset, 4),
            "vx_out": round(float(vx), 4),
            "vy_out": round(float(vy), 4),
            "wz_out": round(float(wz), 4),
        }
        dbg = getattr(self.guard, "last_eval_debug", None)
        if isinstance(dbg, dict) and dbg:
            sel = dbg.get("selected")
            payload["pred_debug"] = {
                "num_candidates": dbg.get("num_candidates", 0),
                "num_valid": dbg.get("num_valid", 0),
                "v_x_allowed": round(float(dbg.get("v_x_allowed", 0.0)), 4),
                "w_nav": round(float(dbg.get("w_nav", 0.0)), 4),
                "in_outer_band": bool(dbg.get("in_outer_band", False)),
                "sel_sv": sel["sv"] if sel else 0.0,
                "sel_w_tag": sel["w_tag"] if sel else "wait",
                "sel_cost": round(float(sel["cost"]), 5) if sel else None,
            }
        self.pub_guard_status.publish(String(data=json.dumps(payload)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["pred_off", "pred_legacy", "pred_new", "pred_current_only"], required=True)
    ap.add_argument("--w1", type=float, default=0.15)
    ap.add_argument("--w2", type=float, default=0.50)
    ap.add_argument("--w3", type=float, default=0.35)
    known, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = None
    try:
        node = ExperimentalEvalGuardNode(mode=known.mode, weights=(known.w1, known.w2, known.w3))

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

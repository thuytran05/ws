#!/usr/bin/env python3
"""Unit tests for ReactiveCornerPacingGuard (existing & continuous corner pacing
combined with frozen RX_B40_KP050_TM15)."""

import os
import sys
import pytest

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

from reactive_corner_pacing_guard import (
    ReactiveCornerPacingGuard,
    compute_corner_pace_scale,
    make_rx_b40_limits,
)


def _feed(guard: ReactiveCornerPacingGuard, t: float, dist: float, offset: float, vx: float, wz: float, vy: float = 0.0):
    sec = int(t)
    nsec = int(round((t - sec) * 1e9))
    near_edge = abs(offset) > 0.70
    sess = {
        "schema_version": "1.0",
        "stamp": {"sec": sec, "nanosec": nsec},
        "state": "NAVIGATING",
        "locked": True,
        "session_id": "sess_cp",
        "source_session_id": "src_cp",
        "person_track_id": 1,
        "goal_attempt_id": "att_cp",
        "mission_id": "mis_cp",
        "obs_fresh": True,
        "depth_proven": True,
        "position_valid": True,
        "camera_ready": True,
        "person_distance_m": dist,
        "near_edge": near_edge,
    }
    obs = {
        "schema_version": "1.0",
        "stamp": {"sec": sec, "nanosec": nsec},
        "source_session_id": "src_cp",
        "camera_ready": True,
        "candidates": [{
            "track_id": 1, "is_confirmed": True, "is_ambiguous": False, "confidence": 0.95,
            "torso_depth_m": dist, "depth_valid": True,
            "center_offset_x_norm": offset, "position_valid": True, "near_edge": near_edge,
        }],
    }
    guard.update_session_state(sess, now_mono=t)
    guard.update_observation(obs, now_mono=t)
    guard.update_scan_sectors(1.5, 1.5, now_mono=t)
    guard.update_cmd_vel(vx, vy, wz, now_mono=t + 0.01)


def test_existing_corner_pacing_exact_formula_and_omega_jump():
    # Straight motion -> scale = 1.0 even at d = 1.95
    assert compute_corner_pace_scale(1.95, 0.05, "existing") == 1.0
    # Close passenger -> scale = 1.0 even at w = 0.20
    assert compute_corner_pace_scale(1.60, 0.20, "existing") == 1.0
    # At d = 1.95, w = 0.10 (not > 0.10) -> 1.0; at w = 0.101 -> 1 - 0.30/0.60 = 0.50 (step jump!)
    assert compute_corner_pace_scale(1.95, 0.10, "existing") == 1.0
    assert pytest.approx(compute_corner_pace_scale(1.95, 0.101, "existing"), abs=1e-6) == 0.50
    # Floor at 0.25 reached at d = 2.10
    assert pytest.approx(compute_corner_pace_scale(2.15, 0.18, "existing"), abs=1e-6) == 0.25


def test_continuous_corner_pacing_has_zero_discontinuity():
    # Continuous at both d = d_start and |w| = w_thresh
    s_at_w = compute_corner_pace_scale(1.90, 0.05, "continuous", d_start=1.50, d_ramp_span=0.50, w_thresh=0.05, w_ramp_span=0.10, min_scale=0.30)
    s_just_w = compute_corner_pace_scale(1.90, 0.0501, "continuous", d_start=1.50, d_ramp_span=0.50, w_thresh=0.05, w_ramp_span=0.10, min_scale=0.30)
    assert s_at_w == 1.0
    assert abs(s_just_w - 1.0) < 1e-3

    s_at_d = compute_corner_pace_scale(1.50, 0.18, "continuous", d_start=1.50, d_ramp_span=0.50, w_thresh=0.05, w_ramp_span=0.10, min_scale=0.30)
    s_just_d = compute_corner_pace_scale(1.5001, 0.18, "continuous", d_start=1.50, d_ramp_span=0.50, w_thresh=0.05, w_ramp_span=0.10, min_scale=0.30)
    assert s_at_d == 1.0
    assert abs(s_just_d - 1.0) < 1e-3

    # Full saturation at d >= 2.00 and w >= 0.15 -> min_scale = 0.30
    s_sat = compute_corner_pace_scale(2.00, 0.15, "continuous", d_start=1.50, d_ramp_span=0.50, w_thresh=0.05, w_ramp_span=0.10, min_scale=0.30)
    assert pytest.approx(s_sat, abs=1e-6) == 0.30


def test_corner_pacing_caps_only_vx_preserves_vy_omega_and_safety():
    guard = ReactiveCornerPacingGuard(limits=make_rx_b40_limits(), pacing_mode="existing")
    assert guard.limits.predictive_fov_enabled is False
    # d=1.95, w=0.15, e=0.30 (inside b=0.40 -> delta_omega=0), vy=0.10
    _feed(guard, t=10.0, dist=1.95, offset=0.30, vx=0.30, wz=0.15, vy=0.10)
    vx, vy, wz, reason = guard.process_velocity(now_mono=10.02)
    assert reason == "ESCORT_VELOCITY_PASS"
    assert pytest.approx(vx, abs=1e-6) == 0.15  # 0.30 * 0.50
    assert pytest.approx(vy, abs=1e-6) == 0.10  # vy unchanged!
    assert pytest.approx(wz, abs=1e-6) == 0.15  # omega unchanged!
    assert guard.last_reactive_debug["cp_active"] is True

    # Near-edge opposing turn conflict stop STILL stops completely
    _feed(guard, t=10.1, dist=1.95, offset=0.80, vx=0.30, wz=0.15, vy=0.0)
    assert guard.process_velocity(now_mono=10.12) == (0.0, 0.0, 0.0, "NAV2_EDGE_TURNING_CONFLICT_STOP")

    # Distance >= 2.5m STILL latches stop
    _feed(guard, t=10.2, dist=2.55, offset=0.10, vx=0.30, wz=0.15, vy=0.0)
    assert guard.process_velocity(now_mono=10.22) == (0.0, 0.0, 0.0, "DISTANCE_EXCEEDED_STOP")

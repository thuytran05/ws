#!/usr/bin/env python3
"""Unit tests for ReactiveVelocityGuard (Rule A step vs Rule B continuous deadband)
and near_edge perception/guard coupling."""

import os
import sys
import pytest

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

from person_tracking.velocity_guard import GuardLimits
from reactive_guard_core import ReactiveVelocityGuard, compute_reactive_trim


def _make_limits(**overrides) -> GuardLimits:
    kw = dict(
        safe_dist_min=1.2,
        safe_dist_max=2.0,
        stop_dist=2.5,
        resume_dist=2.2,
        max_linear_x=0.30,
        max_linear_y=0.20,
        allow_lateral_y=True,
        max_angular_z=0.20,
        trim_angular_max=0.20,
        deadband_offset=0.30,
        trim_kp=0.35,
        near_edge_threshold=0.70,
        near_edge_linear_scale=0.50,
        predictive_fov_enabled=False,
        camera_hfov_deg=60.0,
        camera_x_offset=0.20,
    )
    kw.update(overrides)
    return GuardLimits(**kw)


def _feed_valid(guard: ReactiveVelocityGuard, t: float, dist: float, offset: float, near_edge: bool, vx: float, wz: float, vy: float = 0.0, step: int = 1):
    sec = int(t)
    nsec = int(round((t - sec) * 1e9))
    sess = {
        "schema_version": "1.0",
        "stamp": {"sec": sec, "nanosec": nsec},
        "state": "NAVIGATING",
        "locked": True,
        "session_id": "sess_rx",
        "source_session_id": "src_rx",
        "person_track_id": 1,
        "goal_attempt_id": "att_rx",
        "mission_id": "mis_rx",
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
        "source_session_id": "src_rx",
        "camera_ready": True,
        "candidates": [{
            "track_id": 1,
            "is_confirmed": True,
            "is_ambiguous": False,
            "confidence": 0.95,
            "torso_depth_m": dist,
            "depth_valid": True,
            "center_offset_x_norm": offset,
            "position_valid": True,
            "near_edge": near_edge,
        }],
    }
    guard.update_session_state(sess, now_mono=t)
    guard.update_observation(obs, now_mono=t)
    guard.update_scan_sectors(1.5, 1.5, now_mono=t)
    guard.update_cmd_vel(vx, vy, wz, now_mono=t + 0.01)


def test_continuous_vs_step_deadband_math_and_continuity():
    b, kp, wmax = 0.30, 0.50, 0.20
    # Inside deadband: both zero
    for e in (-0.30, -0.15, 0.0, 0.15, 0.30):
        assert compute_reactive_trim(e, b, kp, wmax, "step") == 0.0
        assert compute_reactive_trim(e, b, kp, wmax, "continuous") == 0.0

    # Just outside deadband (e = +0.3001):
    # Rule A jumps discontinuously by -kp * b = -0.15005 rad/s
    dw_step = compute_reactive_trim(0.3001, b, kp, wmax, "step")
    dw_cont = compute_reactive_trim(0.3001, b, kp, wmax, "continuous")
    assert pytest.approx(dw_step, abs=1e-5) == -0.15005
    assert pytest.approx(dw_cont, abs=1e-6) == -0.00005

    # Rear-camera sign convention: e > 0 -> CW (<0), e < 0 -> CCW (>0)
    assert pytest.approx(compute_reactive_trim(0.50, b, kp, wmax, "continuous"), abs=1e-6) == -0.10
    assert pytest.approx(compute_reactive_trim(-0.50, b, kp, wmax, "continuous"), abs=1e-6) == 0.10

    # Saturation at +/- trim_angular_max
    assert pytest.approx(compute_reactive_trim(0.95, 0.20, 1.00, 0.10, "continuous"), abs=1e-6) == -0.10
    assert pytest.approx(compute_reactive_trim(-0.95, 0.20, 1.00, 0.10, "continuous"), abs=1e-6) == 0.10


def test_predictive_branch_is_always_disabled():
    lim = _make_limits(predictive_fov_enabled=True, deadband_offset=0.40, trim_kp=0.50)
    guard = ReactiveVelocityGuard(limits=lim, trim_law="continuous")
    assert guard.limits.predictive_fov_enabled is False
    _feed_valid(guard, t=10.0, dist=1.5, offset=0.50, near_edge=False, vx=0.30, wz=0.15)
    vx, vy, wz, reason = guard.process_velocity(now_mono=10.02)
    assert reason == "ESCORT_VELOCITY_PASS"
    # delta_omega = -0.50 * (0.50 - 0.40) = -0.05; wz_out = 0.15 - 0.05 = 0.10
    assert pytest.approx(wz, abs=1e-6) == 0.10
    assert pytest.approx(vx, abs=1e-6) == 0.30


def test_near_edge_conflict_stop_and_slowdown_preserved():
    lim = _make_limits(deadband_offset=0.30, trim_kp=0.50, trim_angular_max=0.15, near_edge_threshold=0.70, near_edge_linear_scale=0.50)
    guard = ReactiveVelocityGuard(limits=lim, trim_law="continuous")
    # At e = +0.80 -> delta_omega = -0.50*(0.80-0.30) = -0.25 -> clamped -0.15 (< -0.05)
    # Nav2 turning CCW (+0.12 > 0.05) -> MUST stop with NAV2_EDGE_TURNING_CONFLICT_STOP
    _feed_valid(guard, t=20.0, dist=1.5, offset=0.80, near_edge=True, vx=0.30, wz=0.12)
    vx, vy, wz, reason = guard.process_velocity(now_mono=20.02)
    assert (vx, vy, wz) == (0.0, 0.0, 0.0)
    assert reason == "NAV2_EDGE_TURNING_CONFLICT_STOP"

    # Same e = +0.80, Nav2 straight (wz = 0.0) -> slowdown by 0.50 and CW trim -0.15
    _feed_valid(guard, t=20.1, dist=1.5, offset=0.80, near_edge=True, vx=0.30, wz=0.0)
    vx, vy, wz, reason = guard.process_velocity(now_mono=20.12)
    assert reason == "ESCORT_VELOCITY_PASS"
    assert pytest.approx(vx, abs=1e-6) == 0.15
    assert pytest.approx(wz, abs=1e-6) == -0.15


def test_perception_near_edge_masks_higher_guard_threshold():
    """Demonstrates Section 3 finding: raising near_edge_threshold to 0.80 ONLY in
    VelocityGuard has NO effect when perception still publishes near_edge=True at |e|>0.70."""
    lim = _make_limits(deadband_offset=0.30, trim_kp=0.50, near_edge_threshold=0.80, near_edge_linear_scale=0.50)
    guard = ReactiveVelocityGuard(limits=lim, trim_law="continuous")
    # e = 0.75 <= 0.80 (guard threshold), BUT perception still flags near_edge=True (0.70)
    _feed_valid(guard, t=30.0, dist=1.5, offset=0.75, near_edge=True, vx=0.30, wz=0.0)
    vx, _, _, reason = guard.process_velocity(now_mono=30.02)
    assert reason == "ESCORT_VELOCITY_PASS"
    assert pytest.approx(vx, abs=1e-6) == 0.15  # Still slowed to 50% because obs.near_edge=True!
    assert guard.last_reactive_debug["near_edge_obs"] is True
    assert guard.last_reactive_debug["near_edge_off"] is False
    assert guard.last_reactive_debug["near_edge_eff"] is True

    # Only when perception threshold is ALSO synchronized (obs.near_edge=False at 0.75) does speed stay full
    _feed_valid(guard, t=30.1, dist=1.5, offset=0.75, near_edge=False, vx=0.30, wz=0.0)
    vx2, _, _, reason2 = guard.process_velocity(now_mono=30.12)
    assert reason2 == "ESCORT_VELOCITY_PASS"
    assert pytest.approx(vx2, abs=1e-6) == 0.30
    assert guard.last_reactive_debug["near_edge_eff"] is False


def test_distance_hysteresis_and_zero_nav2_invariance():
    lim = _make_limits(deadband_offset=0.30, trim_kp=0.50)
    guard = ReactiveVelocityGuard(limits=lim, trim_law="continuous")
    # Zero Nav2 command invariance even at large offset
    _feed_valid(guard, t=40.0, dist=1.5, offset=0.65, near_edge=False, vx=0.0, wz=0.0)
    assert guard.process_velocity(now_mono=40.02) == (0.0, 0.0, 0.0, "ZERO_NAV2_CMD")

    # Distance >= 2.5m latches stop; 2.3m stays latched; 2.15m resumes
    _feed_valid(guard, t=40.1, dist=2.55, offset=0.10, near_edge=False, vx=0.30, wz=0.10)
    assert guard.process_velocity(now_mono=40.12) == (0.0, 0.0, 0.0, "DISTANCE_EXCEEDED_STOP")
    _feed_valid(guard, t=40.2, dist=2.30, offset=0.10, near_edge=False, vx=0.30, wz=0.10)
    assert guard.process_velocity(now_mono=40.22) == (0.0, 0.0, 0.0, "DISTANCE_STOP_LATCHED")
    _feed_valid(guard, t=40.3, dist=2.15, offset=0.10, near_edge=False, vx=0.30, wz=0.10)
    vx, _, wz, reason = guard.process_velocity(now_mono=40.32)
    assert reason == "ESCORT_VELOCITY_PASS"
    assert vx > 0.0 and pytest.approx(wz, abs=1e-6) == 0.10


def test_nav2_cancellation_and_reversal_diagnostics():
    lim = _make_limits(deadband_offset=0.08, trim_kp=0.35, trim_angular_max=0.20)
    guard = ReactiveVelocityGuard(limits=lim, trim_law="step")
    # Nav2 requests +0.10 CCW; e = +0.28 -> delta_omega = -0.098 -> wz_out = +0.002 (cancelled!)
    _feed_valid(guard, t=50.0, dist=1.5, offset=0.28, near_edge=False, vx=0.25, wz=0.10)
    _, _, wz, _ = guard.process_velocity(now_mono=50.02)
    assert pytest.approx(wz, abs=1e-4) == 0.002
    assert guard.last_reactive_debug["nav_cancelled"] is True
    assert guard.last_reactive_debug["nav_reversed"] is False

    # Stronger offset e = +0.50 -> delta_omega = -0.175 -> wz_out = -0.075 (reversed!)
    _feed_valid(guard, t=50.1, dist=1.5, offset=0.50, near_edge=False, vx=0.25, wz=0.10)
    _, _, wz2, _ = guard.process_velocity(now_mono=50.12)
    assert pytest.approx(wz2, abs=1e-4) == -0.075
    assert guard.last_reactive_debug["nav_cancelled"] is True
    assert guard.last_reactive_debug["nav_reversed"] is True

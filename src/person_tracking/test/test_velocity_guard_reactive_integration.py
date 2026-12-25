"""Unit and equivalence tests for the integrated non-predictive reactive FOV controller
(RX_B40_KP050_TM15 + cp_cont_d150_w05_m30) in production VelocityGuard.

Covers:
1. Continuous deadband law and exact C0 continuity at e = +/- 0.40.
2. Rear-camera sign convention and trim saturation at +/- 0.15 rad/s.
3. Continuous bilinear corner pacing distance & angular velocity boundaries and C0 continuity.
4. Interaction with distance scaling (2.0-2.5 m), stop/resume hysteresis (2.5/2.2 m),
   near-edge linear reduction (50%), and opposing-turn edge conflict stop.
5. Invalid data handling, safety gates, watchdog active zeroing, and runtime ROS 2 parameters.
6. Numerical equivalence (within 1e-12 tolerance) between production VelocityGuard and
   experimental ReactiveCornerPacingGuard across deterministic grid, randomized state
   transitions, and real recorded Gazebo trace inputs.
7. Dormancy of predictive kinematics/rollout when predictive_fov_enabled=False.
"""

import json
import math
import os
import random
import sys
import pytest

from person_tracking.velocity_guard import GuardLimits, VelocityGuard
from person_tracking.velocity_watchdog import VelocityWatchdog, WatchdogLimits


EXP_CP_DIR = os.path.abspath(
    os.path.join(
        os.path.dirname(__file__),
        "..",
        "experiments",
        "reactive_corner_pacing_eval",
    )
)


def _make_session(
    state="NAVIGATING",
    locked=True,
    dist_m=1.6,
    obs_fresh=True,
    depth_proven=True,
    position_valid=True,
    user_paused=False,
    final_xy_reached=False,
    stamp_sec=10,
    stamp_nsec=0,
    session_id="sess_rx_eq",
):
    return {
        "session_id": session_id,
        "source_session_id": "src_rx_eq",
        "state": state,
        "locked": locked,
        "person_track_id": 7,
        "person_distance_m": dist_m,
        "obs_fresh": obs_fresh,
        "depth_proven": depth_proven,
        "position_valid": position_valid,
        "user_paused": user_paused,
        "final_xy_reached": final_xy_reached,
        "stamp": {"sec": stamp_sec, "nanosec": stamp_nsec},
    }


def _make_obs(
    offset_x_norm=0.0,
    depth_m=1.6,
    near_edge=False,
    depth_valid=True,
    position_valid=True,
    camera_ready=True,
    stamp_sec=10,
    stamp_nsec=0,
):
    return {
        "source_session_id": "src_rx_eq",
        "camera_ready": camera_ready,
        "stamp": {"sec": stamp_sec, "nanosec": stamp_nsec},
        "candidates": [
            {
                "track_id": 7,
                "is_confirmed": True,
                "is_ambiguous": False,
                "position_valid": position_valid,
                "center_offset_x_norm": offset_x_norm,
                "depth_valid": depth_valid,
                "torso_depth_m": depth_m,
                "near_edge": near_edge,
            }
        ],
    }


def _make_real_profile_limits() -> GuardLimits:
    return GuardLimits(
        max_linear_x=0.30,
        max_linear_y=0.20,
        allow_lateral_y=True,
        max_angular_z=0.20,
    )


def _setup_open_guard(guard: VelocityGuard, dist: float, offset: float, near_edge: bool = False, t: float = 100.0):
    guard.update_scan_sectors(2.0, 2.0, now_mono=t)
    guard.update_session_state(_make_session(dist_m=dist, stamp_sec=1, stamp_nsec=0), now_mono=t)
    guard.update_observation(
        _make_obs(offset_x_norm=offset, depth_m=dist, near_edge=near_edge, stamp_sec=1, stamp_nsec=100),
        now_mono=t,
    )


def test_default_production_limits_match_frozen_spec():
    lim = GuardLimits()
    assert lim.predictive_fov_enabled is False
    assert lim.deadband_offset == pytest.approx(0.40)
    assert lim.trim_kp == pytest.approx(0.50)
    assert lim.trim_angular_max == pytest.approx(0.15)
    assert lim.near_edge_threshold == pytest.approx(0.70)
    assert lim.near_edge_linear_scale == pytest.approx(0.50)
    assert lim.corner_pacing_enabled is True
    assert lim.corner_pacing_dist_start == pytest.approx(1.50)
    assert lim.corner_pacing_dist_span == pytest.approx(0.50)
    assert lim.corner_pacing_omega_thresh == pytest.approx(0.05)
    assert lim.corner_pacing_omega_span == pytest.approx(0.10)
    assert lim.corner_pacing_min_scale == pytest.approx(0.30)
    # Preserved distance parameters
    assert lim.safe_dist_min == pytest.approx(1.2)
    assert lim.safe_dist_max == pytest.approx(2.0)
    assert lim.stop_dist == pytest.approx(2.5)
    assert lim.resume_dist == pytest.approx(2.2)


def test_continuous_deadband_continuity_sign_and_saturation():
    guard = VelocityGuard(_make_real_profile_limits())

    # Strictly zero inside [-0.40, +0.40]
    for e in (-0.40, -0.3999, -0.20, 0.0, 0.20, 0.3999, 0.40):
        assert guard.compute_continuous_deadband_trim(e) == 0.0

    # Exact C0 continuity at e = +/- 0.40 (no step discontinuity)
    eps = 1e-6
    assert abs(guard.compute_continuous_deadband_trim(0.40 + eps) - 0.0) < 1e-5
    assert abs(guard.compute_continuous_deadband_trim(-0.40 - eps) - 0.0) < 1e-5

    # Rear-camera sign convention: e > 0 (right) -> CW (< 0); e < 0 (left) -> CCW (> 0)
    assert guard.compute_continuous_deadband_trim(0.50) == pytest.approx(-0.05, abs=1e-9)
    assert guard.compute_continuous_deadband_trim(-0.50) == pytest.approx(0.05, abs=1e-9)
    assert guard.compute_continuous_deadband_trim(0.60) == pytest.approx(-0.10, abs=1e-9)
    assert guard.compute_continuous_deadband_trim(-0.60) == pytest.approx(0.10, abs=1e-9)

    # Saturation at +/- 0.15 rad/s (reached at |e| = 0.70 and clamped beyond)
    assert guard.compute_continuous_deadband_trim(0.70) == pytest.approx(-0.15, abs=1e-9)
    assert guard.compute_continuous_deadband_trim(-0.70) == pytest.approx(0.15, abs=1e-9)
    assert guard.compute_continuous_deadband_trim(0.95) == pytest.approx(-0.15, abs=1e-9)
    assert guard.compute_continuous_deadband_trim(-0.95) == pytest.approx(0.15, abs=1e-9)


def test_corner_pacing_boundaries_continuity_and_invariants():
    guard = VelocityGuard(_make_real_profile_limits())

    # Inactive boundaries: d <= 1.50 or |w| <= 0.05
    for d in (0.80, 1.20, 1.50):
        for w in (-0.30, -0.15, -0.05, 0.0, 0.05, 0.15, 0.30):
            assert guard.compute_corner_pace_scale(d, w) == pytest.approx(1.0, abs=1e-12)
    for d in (1.50, 1.75, 2.00, 2.40):
        for w in (-0.05, -0.02, 0.0, 0.02, 0.05):
            assert guard.compute_corner_pace_scale(d, w) == pytest.approx(1.0, abs=1e-12)

    # Symmetry in +/- omega
    for d in (1.60, 1.75, 2.00, 2.25):
        for w in (0.07, 0.10, 0.15, 0.25):
            assert guard.compute_corner_pace_scale(d, w) == pytest.approx(
                guard.compute_corner_pace_scale(d, -w), abs=1e-12
            )

    # Midpoints & saturation
    # d=1.75 (d_fac=0.5), w=0.10 (w_fac=0.5) => 1 - 0.7 * 0.25 = 0.825
    assert guard.compute_corner_pace_scale(1.75, 0.10) == pytest.approx(0.825, abs=1e-12)
    # d=2.00 (d_fac=1.0), w=0.15 (w_fac=1.0) => 0.30
    assert guard.compute_corner_pace_scale(2.00, 0.15) == pytest.approx(0.30, abs=1e-12)
    # Beyond saturation (d=2.40, w=0.35) => still clamped at 0.30
    assert guard.compute_corner_pace_scale(2.40, 0.35) == pytest.approx(0.30, abs=1e-12)

    # C0 continuity at d = 1.50, d = 2.00, w = 0.05, w = 0.15
    eps = 1e-6
    assert abs(guard.compute_corner_pace_scale(1.50 + eps, 0.20) - 1.0) < 1e-5
    assert abs(guard.compute_corner_pace_scale(2.00, 0.05 + eps) - 1.0) < 1e-5
    assert abs(guard.compute_corner_pace_scale(2.00 - eps, 0.15) - 0.30) < 1e-5
    assert abs(guard.compute_corner_pace_scale(2.00, 0.15 - eps) - 0.30) < 1e-5

    # Corner pacing MUST NOT modify linear.y or angular.z
    t = 100.0
    _setup_open_guard(guard, dist=2.00, offset=0.10, t=t)
    guard.update_cmd_vel(0.30, 0.12, 0.15, now_mono=t + 0.01)
    vx, vy, wz, reason = guard.process_velocity(now_mono=t + 0.02)
    assert reason == "ESCORT_VELOCITY_PASS"
    assert vx == pytest.approx(0.30 * 0.30, abs=1e-9)  # 0.09 m/s
    assert vy == pytest.approx(0.12, abs=1e-9)  # untouched!
    assert wz == pytest.approx(0.15, abs=1e-9)  # untouched (inside deadband)!
    assert guard.last_corner_pacing_active is True
    assert guard.last_corner_pace_scale == pytest.approx(0.30, abs=1e-9)


def test_interaction_with_distance_scaling_hysteresis_and_near_edge():
    guard = VelocityGuard(_make_real_profile_limits())
    t = 100.0

    # 1. Distance scaling (2.0..2.5m) combined with corner pacing:
    # At d=2.10, dist_scale = 0.80 -> v_x_before_cp = 0.30 * 0.80 = 0.24
    # At w=0.15, pace_scale = 0.30 -> cp_cap = 0.30 * 0.30 = 0.09 < 0.24 -> cp wins (0.09)
    _setup_open_guard(guard, dist=2.10, offset=0.0, t=t)
    guard.update_cmd_vel(0.30, 0.0, 0.15, now_mono=t + 0.01)
    vx, _, wz, r = guard.process_velocity(now_mono=t + 0.02)
    assert r == "ESCORT_VELOCITY_PASS"
    assert vx == pytest.approx(0.09, abs=1e-9)
    assert wz == pytest.approx(0.15, abs=1e-9)

    # At d=2.40, dist_scale = 0.20 -> v_x_before_cp = 0.30 * 0.20 = 0.06 < cp_cap (0.09) -> dist scaling wins (0.06)
    guard.update_session_state(_make_session(dist_m=2.40, stamp_sec=1, stamp_nsec=200), now_mono=t + 0.05)
    guard.update_observation(_make_obs(offset_x_norm=0.0, depth_m=2.40, stamp_sec=1, stamp_nsec=200), now_mono=t + 0.05)
    guard.update_cmd_vel(0.30, 0.0, 0.15, now_mono=t + 0.06)
    vx2, _, _, r2 = guard.process_velocity(now_mono=t + 0.07)
    assert r2 == "ESCORT_VELOCITY_PASS"
    assert vx2 == pytest.approx(0.06, abs=1e-9)

    # 2. Near-edge 50% reduction applies AFTER corner pacing (multiplicative safety floor)
    # At d=2.00, w=0.15 (CCW), offset=-0.80 (left -> delta_omega=+0.15 CCW, same sign -> no conflict)
    # cp_cap = 0.09 -> near_edge 50% -> 0.045; wz = clamp(0.15 + 0.15, -0.20, 0.20) = 0.20
    guard.update_session_state(_make_session(dist_m=2.00, stamp_sec=1, stamp_nsec=300), now_mono=t + 0.10)
    guard.update_observation(
        _make_obs(offset_x_norm=-0.80, depth_m=2.00, near_edge=True, stamp_sec=1, stamp_nsec=300),
        now_mono=t + 0.10,
    )
    guard.update_cmd_vel(0.30, 0.0, 0.15, now_mono=t + 0.11)
    vx3, _, wz3, r3 = guard.process_velocity(now_mono=t + 0.12)
    assert r3 == "ESCORT_VELOCITY_PASS"
    assert vx3 == pytest.approx(0.045, abs=1e-9)
    assert wz3 == pytest.approx(0.20, abs=1e-9)

    # 3. Near-edge opposing-turn conflict stop preserved
    # offset=+0.80 -> delta_omega=-0.15 CW while angular_z_in=+0.15 CCW -> STOP!
    guard.update_observation(
        _make_obs(offset_x_norm=0.80, depth_m=2.00, near_edge=True, stamp_sec=1, stamp_nsec=400),
        now_mono=t + 0.15,
    )
    guard.update_cmd_vel(0.30, 0.0, 0.15, now_mono=t + 0.16)
    vx4, vy4, wz4, r4 = guard.process_velocity(now_mono=t + 0.17)
    assert (vx4, vy4, wz4) == (0.0, 0.0, 0.0)
    assert r4 == "NAV2_EDGE_TURNING_CONFLICT_STOP"

    # 4. Distance stop >= 2.50 m and hysteresis resume <= 2.20 m preserved
    guard.update_session_state(_make_session(dist_m=2.50, stamp_sec=1, stamp_nsec=500), now_mono=t + 0.20)
    guard.update_observation(_make_obs(offset_x_norm=0.0, depth_m=2.50, stamp_sec=1, stamp_nsec=500), now_mono=t + 0.20)
    guard.update_cmd_vel(0.30, 0.0, 0.10, now_mono=t + 0.21)
    assert guard.process_velocity(now_mono=t + 0.22) == (0.0, 0.0, 0.0, "DISTANCE_EXCEEDED_STOP")
    assert guard.distance_stop_latched is True

    # Still latched at 2.30 m
    guard.update_session_state(_make_session(dist_m=2.30, stamp_sec=1, stamp_nsec=600), now_mono=t + 0.25)
    guard.update_observation(_make_obs(offset_x_norm=0.0, depth_m=2.30, stamp_sec=1, stamp_nsec=600), now_mono=t + 0.25)
    guard.update_cmd_vel(0.30, 0.0, 0.10, now_mono=t + 0.26)
    assert guard.process_velocity(now_mono=t + 0.27) == (0.0, 0.0, 0.0, "DISTANCE_STOP_LATCHED")

    # Resumes at 2.20 m
    guard.update_session_state(_make_session(dist_m=2.20, stamp_sec=1, stamp_nsec=700), now_mono=t + 0.30)
    guard.update_observation(_make_obs(offset_x_norm=0.0, depth_m=2.20, stamp_sec=1, stamp_nsec=700), now_mono=t + 0.30)
    guard.update_cmd_vel(0.30, 0.0, 0.0, now_mono=t + 0.31)
    vx5, _, _, r5 = guard.process_velocity(now_mono=t + 0.32)
    assert r5 == "ESCORT_VELOCITY_PASS"
    assert guard.distance_stop_latched is False
    assert vx5 == pytest.approx(0.30 * 0.60, abs=1e-9)


def test_invalid_inputs_safety_gates_and_watchdog():
    guard = VelocityGuard(_make_real_profile_limits())
    t = 100.0
    _setup_open_guard(guard, dist=1.60, offset=0.20, t=t)

    # NaN / Inf cmd_vel rejected
    guard.update_cmd_vel(float("nan"), 0.0, 0.0, now_mono=t + 0.01)
    assert guard.process_velocity(now_mono=t + 0.02) == (0.0, 0.0, 0.0, "INVALID_NUMERIC_VALUE")

    # Zero Nav2 command invariance
    guard.update_cmd_vel(0.0, 0.0, 0.0, now_mono=t + 0.03)
    assert guard.process_velocity(now_mono=t + 0.04) == (0.0, 0.0, 0.0, "ZERO_NAV2_CMD")

    # Camera not ready -> immediate zeroing
    guard.update_observation(
        _make_obs(offset_x_norm=0.0, depth_m=1.6, camera_ready=False, stamp_sec=1, stamp_nsec=200),
        now_mono=t + 0.05,
    )
    guard.update_cmd_vel(0.25, 0.0, 0.05, now_mono=t + 0.06)
    vx, vy, wz, r = guard.process_velocity(now_mono=t + 0.07)
    assert (vx, vy, wz) == (0.0, 0.0, 0.0)
    assert "CAMERA" in r

    # Watchdog timeout active zeroing remains intact
    wd = VelocityWatchdog(
        WatchdogLimits(timeout_sec=0.15, max_linear_x=0.30, max_linear_y=0.20, max_angular_z=0.20)
    )
    ok, _ = wd.update_cmd_vel(0.20, 0.05, 0.15, now_mono=t)
    assert ok is True
    wvx, wvy, wwz, wr = wd.process_velocity(now_mono=t + 0.05)
    assert (wvx, wvy, wwz) == (pytest.approx(0.20), pytest.approx(0.05), pytest.approx(0.15))
    assert wr == "FORWARD_VALID"
    tvx, tvy, twz, tr = wd.process_velocity(now_mono=t + 0.25)
    assert (tvx, tvy, twz) == (0.0, 0.0, 0.0)
    assert "TIMEOUT_EXCEEDED_ACTIVE_ZERO" in tr


def test_bit_for_bit_equivalence_with_experimental_wrapper():
    """Verify exact equivalence between production VelocityGuard and
    ReactiveCornerPacingGuard(cp_cont_d150_w05_m30) across:
    1) Deterministic grid of (dist, offset, vx, vy, wz, near_edge)
    2) 1000-step randomized state-machine / edge / fault sequence
    3) Recorded Gazebo trace ticks from C03, C08, C10, H03, S01 (if present)
    """
    if EXP_CP_DIR not in sys.path:
        sys.path.insert(0, EXP_CP_DIR)
    from reactive_corner_pacing_guard import ReactiveCornerPacingGuard  # noqa: E402

    prod = VelocityGuard(_make_real_profile_limits())
    exp = ReactiveCornerPacingGuard(
        limits=_make_real_profile_limits(),
        pacing_mode="continuous",
        d_start=1.50,
        d_ramp_span=0.50,
        w_thresh=0.05,
        w_ramp_span=0.10,
        min_scale=0.30,
    )

    # --- Part A: Deterministic grid ---
    t = 100.0
    seq = 1
    for dist in (0.90, 1.49, 1.50, 1.65, 1.75, 1.99, 2.00, 2.15, 2.35, 2.49, 2.50, 2.60, 2.20):
        for offset in (-0.95, -0.71, -0.70, -0.55, -0.40, -0.20, 0.0, 0.20, 0.40, 0.55, 0.70, 0.71, 0.95):
            for vx_in in (-0.05, 0.0, 0.12, 0.30, 0.40):
                for wz_in in (-0.25, -0.15, -0.05, 0.0, 0.05, 0.10, 0.15, 0.25):
                    vy_in = 0.08 if (seq % 3 == 0) else 0.0
                    ne = (abs(offset) > 0.70) or (seq % 11 == 0)
                    seq += 1
                    t += 0.05
                    sess = _make_session(dist_m=dist, stamp_sec=seq, stamp_nsec=0)
                    obs = _make_obs(offset_x_norm=offset, depth_m=dist, near_edge=ne, stamp_sec=seq, stamp_nsec=100)
                    for g in (prod, exp):
                        g.update_scan_sectors(1.5, 1.5, now_mono=t)
                        g.update_session_state(sess, now_mono=t)
                        g.update_observation(obs, now_mono=t)
                        g.update_cmd_vel(vx_in, vy_in, wz_in, now_mono=t + 0.01)
                    pvx, pvy, pwz, pr = prod.process_velocity(now_mono=t + 0.02)
                    evx, evy, ewz, er = exp.process_velocity(now_mono=t + 0.02)
                    assert pr == er, f"Reason mismatch at d={dist}, e={offset}, vx={vx_in}, wz={wz_in}: {pr} vs {er}"
                    assert pvx == pytest.approx(evx, abs=1e-12)
                    assert pvy == pytest.approx(evy, abs=1e-12)
                    assert pwz == pytest.approx(ewz, abs=1e-12)
                    assert prod.is_gate_open == exp.is_gate_open
                    assert prod.distance_stop_latched == exp.distance_stop_latched

    # --- Part B: Randomized 1,000-step stress sequence including faults & pause ---
    rng = random.Random(20261225)
    prod2 = VelocityGuard(_make_real_profile_limits())
    exp2 = ReactiveCornerPacingGuard(
        limits=_make_real_profile_limits(),
        pacing_mode="continuous",
        d_start=1.50,
        d_ramp_span=0.50,
        w_thresh=0.05,
        w_ramp_span=0.10,
        min_scale=0.30,
    )
    t = 500.0
    for step in range(1, 1001):
        t += 0.05
        mode = rng.random()
        state = "NAVIGATING"
        user_paused = False
        final_xy = False
        cam_ready = True
        pos_valid = True
        dep_valid = True
        obs_fresh = True
        if mode < 0.05:
            state = "WAITING_FOR_PASSENGER"
        elif mode < 0.08:
            state = "PAUSED"
            user_paused = True
        elif mode < 0.11:
            final_xy = True
        elif mode < 0.14:
            cam_ready = False
        elif mode < 0.17:
            pos_valid = False
        elif mode < 0.20:
            dep_valid = False

        dist = rng.uniform(0.7, 2.7)
        offset = rng.uniform(-0.98, 0.98)
        vx_in = rng.uniform(-0.05, 0.38)
        vy_in = rng.uniform(-0.18, 0.18)
        wz_in = rng.uniform(-0.30, 0.30)
        left_d = rng.uniform(0.25, 2.0)
        right_d = rng.uniform(0.25, 2.0)

        sess = _make_session(
            state=state,
            dist_m=dist,
            obs_fresh=obs_fresh,
            depth_proven=dep_valid,
            position_valid=pos_valid,
            user_paused=user_paused,
            final_xy_reached=final_xy,
            stamp_sec=step,
            stamp_nsec=0,
        )
        obs = _make_obs(
            offset_x_norm=offset if pos_valid else None,
            depth_m=dist if dep_valid else 0.0,
            near_edge=abs(offset) > 0.70,
            depth_valid=dep_valid,
            position_valid=pos_valid,
            camera_ready=cam_ready,
            stamp_sec=step,
            stamp_nsec=100,
        )
        send_cmd = rng.random() > 0.05
        for g in (prod2, exp2):
            g.update_scan_sectors(left_d, right_d, now_mono=t)
            g.update_session_state(sess, now_mono=t)
            g.update_observation(obs, now_mono=t)
            if send_cmd:
                g.update_cmd_vel(vx_in, vy_in, wz_in, now_mono=t + 0.01)

        pvx, pvy, pwz, pr = prod2.process_velocity(now_mono=t + 0.02)
        evx, evy, ewz, er = exp2.process_velocity(now_mono=t + 0.02)
        assert (pr, prod2.is_gate_open, prod2.distance_stop_latched) == (
            er,
            exp2.is_gate_open,
            exp2.distance_stop_latched,
        ), f"Step {step} state mismatch: {(pr, prod2.is_gate_open)} vs {(er, exp2.is_gate_open)}"
        assert pvx == pytest.approx(evx, abs=1e-12)
        assert pvy == pytest.approx(evy, abs=1e-12)
        assert pwz == pytest.approx(ewz, abs=1e-12)
        assert prod2.evaluate_resume_readiness(now_mono=t + 0.02) == exp2.evaluate_resume_readiness(now_mono=t + 0.02)

    # --- Part C: Real Gazebo recorded traces replay (C03, C08, C10, H03, S01) ---
    import glob as _glob

    traces_dir = os.path.join(EXP_CP_DIR, "results", "gazebo_trials")
    trace_files = []
    for cid in ("C03", "C08", "C10", "H03", "S01"):
        matches = sorted(_glob.glob(os.path.join(traces_dir, f"{cid}_*__cp_cont_d150_w05_m30__s421.json")))
        trace_files.extend(matches[:1])
    assert len(trace_files) == 5, f"Expected 5 recorded Gazebo traces, got {trace_files}"
    replayed_ticks = 0
    for tf in trace_files:
        with open(tf, "r", encoding="utf-8") as f:
            data = json.load(f)
        ticks = data.get("trace", [])
        pg = VelocityGuard(_make_real_profile_limits())
        eg = ReactiveCornerPacingGuard(
            limits=_make_real_profile_limits(),
            pacing_mode="continuous",
            d_start=1.50,
            d_ramp_span=0.50,
            w_thresh=0.05,
            w_ramp_span=0.10,
            min_scale=0.30,
        )
        t = 1000.0
        for idx, tk in enumerate(ticks, start=1):
            dist = tk.get("dist")
            offset = tk.get("offset")
            if dist is None or offset is None or dist <= 0.0 or abs(offset) > 1.0:
                continue
            vx_in = float(tk.get("nav_vx", 0.0))
            vy_in = float(tk.get("nav_vy", 0.0))
            wz_in = float(tk.get("nav_wz", 0.0))
            ne = bool(tk.get("near_edge_eff", abs(float(offset)) > 0.70))
            t += 0.05
            sess = _make_session(dist_m=float(dist), stamp_sec=idx, stamp_nsec=0)
            obs = _make_obs(
                offset_x_norm=float(offset),
                depth_m=float(dist),
                near_edge=ne,
                stamp_sec=idx,
                stamp_nsec=100,
            )
            for g in (pg, eg):
                g.update_scan_sectors(1.5, 1.5, now_mono=t)
                g.update_session_state(sess, now_mono=t)
                g.update_observation(obs, now_mono=t)
                g.update_cmd_vel(vx_in, vy_in, wz_in, now_mono=t + 0.01)
            pvx, pvy, pwz, pr = pg.process_velocity(now_mono=t + 0.02)
            evx, evy, ewz, er = eg.process_velocity(now_mono=t + 0.02)
            assert pr == er
            assert pvx == pytest.approx(evx, abs=1e-12)
            assert pvy == pytest.approx(evy, abs=1e-12)
            assert pwz == pytest.approx(ewz, abs=1e-12)
            assert pg.is_gate_open == eg.is_gate_open
            assert pg.distance_stop_latched == eg.distance_stop_latched
            replayed_ticks += 1
    assert replayed_ticks >= 3000


def test_predictive_path_is_dormant_when_disabled():
    """Verify neither _update_passenger_kinematics nor _select_predictive_twist runs
    when predictive_fov_enabled=False (default production mode)."""
    guard = VelocityGuard(_make_real_profile_limits())
    assert guard.limits.predictive_fov_enabled is False

    def _forbid(*args, **kwargs):
        raise AssertionError("Predictive helper must NOT be invoked when predictive_fov_enabled=False")

    guard._update_passenger_kinematics = _forbid
    guard._select_predictive_twist = _forbid

    t = 100.0
    _setup_open_guard(guard, dist=1.80, offset=0.65, near_edge=False, t=t)
    guard.update_cmd_vel(0.30, 0.05, 0.18, now_mono=t + 0.01)
    vx, vy, wz, reason = guard.process_velocity(now_mono=t + 0.02)
    assert reason == "ESCORT_VELOCITY_PASS"
    assert vx > 0.0
    assert guard._prev_p_base is None
    assert guard._person_vel_base == (0.0, 0.0)
    assert guard.last_predicted_max_offset == 0.0


def test_velocity_guard_node_runtime_parameters():
    """Verify ROS 2 VelocityGuardNode declares and loads exact frozen defaults at runtime."""
    import rclpy
    from person_tracking.velocity_guard_node import VelocityGuardNode

    was_init = rclpy.ok()
    if not was_init:
        rclpy.init()
    node = None
    try:
        node = VelocityGuardNode()
        assert node.get_parameter("predictive_fov_enabled").value is False
        assert node.get_parameter("deadband_offset").value == pytest.approx(0.40)
        assert node.get_parameter("trim_kp").value == pytest.approx(0.50)
        assert node.get_parameter("trim_angular_max").value == pytest.approx(0.15)
        assert node.get_parameter("near_edge_threshold").value == pytest.approx(0.70)
        assert node.get_parameter("near_edge_linear_scale").value == pytest.approx(0.50)
        assert node.get_parameter("corner_pacing_enabled").value is True
        assert node.get_parameter("corner_pacing_dist_start").value == pytest.approx(1.50)
        assert node.get_parameter("corner_pacing_dist_span").value == pytest.approx(0.50)
        assert node.get_parameter("corner_pacing_omega_thresh").value == pytest.approx(0.05)
        assert node.get_parameter("corner_pacing_omega_span").value == pytest.approx(0.10)
        assert node.get_parameter("corner_pacing_min_scale").value == pytest.approx(0.30)
        # Verify GuardLimits instance inside node received the exact runtime parameters
        assert node.guard.limits.predictive_fov_enabled is False
        assert node.guard.limits.deadband_offset == pytest.approx(0.40)
        assert node.guard.limits.trim_kp == pytest.approx(0.50)
        assert node.guard.limits.trim_angular_max == pytest.approx(0.15)
        assert node.guard.limits.corner_pacing_enabled is True
        assert node.guard.limits.corner_pacing_dist_start == pytest.approx(1.50)
        assert node.guard.limits.corner_pacing_dist_span == pytest.approx(0.50)
        assert node.guard.limits.corner_pacing_omega_thresh == pytest.approx(0.05)
        assert node.guard.limits.corner_pacing_omega_span == pytest.approx(0.10)
        assert node.guard.limits.corner_pacing_min_scale == pytest.approx(0.30)
    finally:
        if node is not None:
            node.destroy_node()
        if not was_init and rclpy.ok():
            rclpy.shutdown()

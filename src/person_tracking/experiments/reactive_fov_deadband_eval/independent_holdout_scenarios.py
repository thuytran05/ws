#!/usr/bin/env python3
"""Independent unseen Gazebo holdout scenarios on full 22_10_c7 World (Section 7).

Strictly DISJOINT routes from C01..C12 (R1..R6) and NEVER used during 2D parameter
screening or config selection. All reactive parameters are frozen BEFORE running
any of these 4 holdout scenarios.
"""

import math
from typing import Dict, List
import os
import sys

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
GZ_PREV_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_gazebo_map_eval"))
if GZ_PREV_DIR not in sys.path:
    sys.path.insert(0, GZ_PREV_DIR)

from scenarios_22c7 import RouteSpec, ScenarioCombo  # noqa: E402


HOLDOUT_ROUTES: Dict[str, RouteSpec] = {
    "HR1_food_baggage_right": RouteSpec(
        route_id="HR1_food_baggage_right",
        category="narrow_right_turn",
        start_name="food_court",
        goal_name="baggage",
        start_pose=(23.70, 48.00, -math.pi / 2.0),
        goal_pose=(12.80, 44.70, math.pi),
        uses_survey_waypoint=False,
        description="Holdout ngoặt phải hành lang hẹp (food_court -> baggage, 11.8m, R -49.4°, p10_clr 0.45m)",
    ),
    "HR2_b3_checkin_left": RouteSpec(
        route_id="HR2_b3_checkin_left",
        category="sharp_left_turn",
        start_name="gate_b3",
        goal_name="checkin",
        start_pose=(84.975, 45.525, math.pi),
        goal_pose=(79.325, 31.425, -math.pi / 2.0),
        uses_survey_waypoint=False,
        description="Holdout ngoặt trái gắt (gate_b3 -> checkin, 18.2m, L +78.1°, min_clr 0.40m)",
    ),
    "HR3_checkin_b3_right": RouteSpec(
        route_id="HR3_checkin_b3_right",
        category="sharp_right_turn",
        start_name="checkin",
        goal_name="gate_b3",
        start_pose=(79.325, 31.425, math.pi / 2.0),
        goal_pose=(84.975, 45.525, 0.0),
        uses_survey_waypoint=False,
        description="Holdout ngoặt phải dài (checkin -> gate_b3, 18.4m, R -68.6°, min_clr 0.40m)",
    ),
    "HR4_b3_b1_right": RouteSpec(
        route_id="HR4_b3_b1_right",
        category="corridor_into_alcove",
        start_name="gate_b3",
        goal_name="gate_b1",
        start_pose=(84.975, 45.525, math.pi),
        goal_pose=(68.175, 48.175, math.pi / 2.0),
        uses_survey_waypoint=False,
        description="Holdout rẽ phải vào hốc B1 (gate_b3 -> gate_b1, 17.6m, R -33.3°, min_clr 0.45m)",
    ),
}


HOLDOUT_COMBOS: List[ScenarioCombo] = [
    ScenarioCombo(
        combo_id="H01_HR1_narrow_right_pre_offset",
        route_id="HR1_food_baggage_right",
        behavior="pre_turn_offset",
        person_speed=0.30,
        lat_bias_m=-0.42,
        max_sim_sec=85.0,
        description="Holdout: ngoặt phải hẹp food_court->baggage, khách lệch ngang -0.42m",
    ),
    ScenarioCombo(
        combo_id="H02_HR2_b3_checkin_left_swerve",
        route_id="HR2_b3_checkin_left",
        behavior="mid_turn_lateral",
        person_speed=0.31,
        swerve_amp_m=0.34,
        swerve_freq_hz=0.14,
        max_sim_sec=100.0,
        description="Holdout: ngoặt trái gắt gate_b3->checkin, khách lách ngang 0.34m",
    ),
    ScenarioCombo(
        combo_id="H03_HR3_checkin_b3_right_slower",
        route_id="HR3_checkin_b3_right",
        behavior="slower",
        person_speed=0.22,
        init_dist_m=1.40,
        max_sim_sec=115.0,
        description="Holdout: ngoặt phải checkin->gate_b3, khách đi chậm 0.22 m/s gần ngưỡng 2.0-2.5m",
    ),
    ScenarioCombo(
        combo_id="H04_HR4_b3_b1_stop_noisy",
        route_id="HR4_b3_b1_right",
        behavior="noisy_drop",
        person_speed=0.31,
        stop_window_sec=(26.0, 30.0),
        noise_depth_std=0.05,
        noise_offset_std=0.04,
        frame_drop_prob=0.025,
        invalid_obs_prob=0.015,
        max_sim_sec=110.0,
        description="Holdout: tuyến gate_b3->gate_b1, khách dừng 4s + nhiễu cảm biến & rơi khung hình",
    ),
]

HOLDOUT_COMBO_MAP = {c.combo_id: c for c in HOLDOUT_COMBOS}

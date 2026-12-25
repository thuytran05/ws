#!/usr/bin/env python3
"""Brand-new independent unseen slow-passenger left/right corner scenarios on
airport_22_10_c7.sdf (Section 6).

Strictly unused during corner-pacing parameter tuning (which only uses C08 and C10
as development/diagnostic scenarios). All methods (rx_b40_orig, cp_selected, pred_new)
are evaluated on S01..S04 strictly AFTER freezing parameters."""

import os
import sys
from typing import Dict, List

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
GZ_PREV_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_gazebo_map_eval"))
RX_EVAL_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "reactive_fov_deadband_eval"))
for _d in (GZ_PREV_DIR, RX_EVAL_DIR):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from scenarios_22c7 import ROUTES, RouteSpec, ScenarioCombo  # noqa: E402
from independent_holdout_scenarios import HOLDOUT_ROUTES  # noqa: E402


NEW_SLOW_COMBOS: List[ScenarioCombo] = [
    ScenarioCombo(
        combo_id="S01_R2_left_slow_022",
        route_id="R2_left_turn",
        behavior="slower",
        person_speed=0.22,
        init_dist_m=1.45,
        max_sim_sec=115.0,
        description="Độc lập mới: ngoặt trái +74.9° checkin->gate_b2, khách đi chậm 0.22 m/s",
    ),
    ScenarioCombo(
        combo_id="S02_HR2_b3_checkin_left_slow_021",
        route_id="HR2_b3_checkin_left",
        behavior="slower",
        person_speed=0.21,
        init_dist_m=1.45,
        max_sim_sec=120.0,
        description="Độc lập mới: ngoặt trái gắt +78.1° gate_b3->checkin, khách đi chậm 0.21 m/s",
    ),
    ScenarioCombo(
        combo_id="S03_HR1_narrow_right_slow_021",
        route_id="HR1_food_baggage_right",
        behavior="slower",
        person_speed=0.21,
        init_dist_m=1.45,
        max_sim_sec=95.0,
        description="Độc lập mới: ngoặt phải hẹp -49.4° food_court->baggage, khách đi chậm 0.21 m/s",
    ),
    ScenarioCombo(
        combo_id="S04_R6_narrow_left_slow_bias",
        route_id="R6_narrow_turn",
        behavior="slower",
        person_speed=0.21,
        init_dist_m=1.45,
        lat_bias_m=0.20,
        max_sim_sec=95.0,
        description="Độc lập mới: ngoặt trái hẹp +51.6° baggage->food_court, khách đi chậm 0.21 m/s + lệch +0.20m",
    ),
]

NEW_SLOW_COMBO_MAP: Dict[str, ScenarioCombo] = {c.combo_id: c for c in NEW_SLOW_COMBOS}

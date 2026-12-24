#!/usr/bin/env python3
"""Fixed route catalog (6 representative routes on full 22_10_c7) and 12 fair
route x passenger-behavior scenarios for Section 4, 6 & 7 evaluation.

Selection of routes is strictly based on geometric analysis of real Nav2 global
paths (length, smoothed turn count/angles, L/R direction, S-turns, clearance),
NEVER on FOV method performance.
"""

from dataclasses import dataclass
import math
from typing import Dict, List, Tuple


@dataclass(frozen=True)
class RouteSpec:
    route_id: str
    category: str
    start_name: str
    goal_name: str
    start_pose: Tuple[float, float, float]  # (x, y, yaw) aligned with corridor entry
    goal_pose: Tuple[float, float, float]   # (x, y, yaw)
    uses_survey_waypoint: bool
    description: str


@dataclass(frozen=True)
class ScenarioCombo:
    combo_id: str
    route_id: str
    behavior: str
    # Supported fair behaviors (time/corridor-progress driven, NEVER chasing camera yaw):
    # - steady_follow     : steady speed behind robot along corridor reference path
    # - slower            : slower than robot (0.21 m/s), activates 2.0-2.5m distance scaling
    # - pre_turn_offset   : persistent lateral offset inside corridor before/during turn
    # - mid_turn_lateral  : smooth sinusoidal lateral movement across corridor during turn
    # - stop_then_resume  : pauses inside stop_window_sec then resumes walking
    # - noisy_drop        : controlled measurement noise + frame drop + invalid depth
    person_speed: float = 0.32
    init_dist_m: float = 1.45
    lat_bias_m: float = 0.0
    swerve_amp_m: float = 0.0
    swerve_freq_hz: float = 0.14
    stop_window_sec: Tuple[float, float] = (0.0, 0.0)
    noise_depth_std: float = 0.0
    noise_offset_std: float = 0.0
    frame_drop_prob: float = 0.0
    invalid_obs_prob: float = 0.0
    max_sim_sec: float = 115.0
    description: str = ""


ROUTES: Dict[str, RouteSpec] = {
    "R1_straight": RouteSpec(
        route_id="R1_straight",
        category="straight",
        start_name="gate_b2",
        goal_name="gate_b3",
        start_pose=(75.575, 45.575, 0.0),
        goal_pose=(84.975, 45.525, 0.0),
        uses_survey_waypoint=False,
        description="Tuyến tương đối thẳng (gate_b2 -> gate_b3, 9.5m, 0 góc cua, khoảng hở 1.40m)",
    ),
    "R2_left_turn": RouteSpec(
        route_id="R2_left_turn",
        category="left_turn",
        start_name="checkin",
        goal_name="gate_b2",
        start_pose=(79.325, 31.425, math.pi / 2.0),
        goal_pose=(75.575, 45.575, math.pi),
        uses_survey_waypoint=False,
        description="Tuyến ngoặt trái rõ (checkin -> gate_b2, 17.0m, L +74.9°, min_clr 0.36m)",
    ),
    "R3_right_turn": RouteSpec(
        route_id="R3_right_turn",
        category="right_turn",
        start_name="gate_b2",
        goal_name="checkin",
        start_pose=(75.575, 45.575, 0.0),
        goal_pose=(79.325, 31.425, -math.pi / 2.0),
        uses_survey_waypoint=False,
        description="Tuyến ngoặt phải rõ (gate_b2 -> checkin, 16.9m, R -75.3°, min_clr 0.36m)",
    ),
    "R4_s_turn_lr": RouteSpec(
        route_id="R4_s_turn_lr",
        category="s_turn_lr",
        start_name="checkin",
        goal_name="gate_b1",
        start_pose=(79.325, 31.425, math.pi / 2.0),
        goal_pose=(68.175, 48.175, math.pi / 2.0),
        uses_survey_waypoint=False,
        description="Tuyến ngoặt trái rồi ngoặt phải từ places.json (checkin -> gate_b1, 25.1m, LR +74.9°/-37.1°)",
    ),
    "R5_multi_turn_alcove": RouteSpec(
        route_id="R5_multi_turn_alcove",
        category="multi_turn_consecutive",
        start_name="wp_alcove_b1 (waypoint khảo sát)",
        goal_name="wp_checkin_mid (waypoint khảo sát)",
        start_pose=(68.80, 53.50, -math.pi / 2.0),
        goal_pose=(79.35, 38.00, -math.pi / 2.0),
        uses_survey_waypoint=True,
        description="Tuyến 2 góc cua ~90° liên tiếp L->R dùng waypoint khảo sát hợp lệ (68.80,53.50 -> 79.35,38.00, ~23.5m)",
    ),
    "R6_narrow_turn": RouteSpec(
        route_id="R6_narrow_turn",
        category="narrow_corridor_turn",
        start_name="baggage",
        goal_name="food_court",
        start_pose=(12.80, 44.70, 0.0),
        goal_pose=(23.70, 48.00, math.pi / 2.0),
        uses_survey_waypoint=False,
        description="Tuyến có góc cua trong hành lang tương đối hẹp (baggage -> food_court, 11.9m, L +51.6°, p10_clr 0.51m)",
    ),
}


# 12 pre-registered Route x Passenger-Behavior combinations (Section 7)
COMBOS: List[ScenarioCombo] = [
    ScenarioCombo(
        combo_id="C01_R1_straight_steady",
        route_id="R1_straight",
        behavior="steady_follow",
        person_speed=0.32,
        max_sim_sec=65.0,
        description="Tuyến thẳng gate_b2->gate_b3, khách đi đều phía sau (đối chứng nền)",
    ),
    ScenarioCombo(
        combo_id="C02_R2_left_steady",
        route_id="R2_left_turn",
        behavior="steady_follow",
        person_speed=0.32,
        max_sim_sec=95.0,
        description="Ngoặt trái checkin->gate_b2, khách đi đều phía sau",
    ),
    ScenarioCombo(
        combo_id="C03_R2_left_pre_offset",
        route_id="R2_left_turn",
        behavior="pre_turn_offset",
        person_speed=0.30,
        lat_bias_m=0.52,
        max_sim_sec=100.0,
        description="Ngoặt trái checkin->gate_b2, khách lệch ngang (+0.52m) trước và khi vào cua",
    ),
    ScenarioCombo(
        combo_id="C04_R2_left_stop_resume",
        route_id="R2_left_turn",
        behavior="stop_then_resume",
        person_speed=0.32,
        stop_window_sec=(36.0, 41.0),
        max_sim_sec=110.0,
        description="Ngoặt trái checkin->gate_b2, khách dừng 5s gần góc cua rồi đi tiếp",
    ),
    ScenarioCombo(
        combo_id="C05_R3_right_steady",
        route_id="R3_right_turn",
        behavior="steady_follow",
        person_speed=0.32,
        max_sim_sec=95.0,
        description="Ngoặt phải gate_b2->checkin, khách đi đều phía sau",
    ),
    ScenarioCombo(
        combo_id="C06_R3_right_pre_offset",
        route_id="R3_right_turn",
        behavior="pre_turn_offset",
        person_speed=0.30,
        lat_bias_m=-0.52,
        max_sim_sec=100.0,
        description="Ngoặt phải gate_b2->checkin, khách lệch ngang (-0.52m) trước và khi vào cua",
    ),
    ScenarioCombo(
        combo_id="C07_R3_right_mid_lateral",
        route_id="R3_right_turn",
        behavior="mid_turn_lateral",
        person_speed=0.31,
        swerve_amp_m=0.45,
        swerve_freq_hz=0.14,
        max_sim_sec=100.0,
        description="Ngoặt phải gate_b2->checkin, khách di chuyển ngang qua lại (±0.45m) khi rẽ",
    ),
    ScenarioCombo(
        combo_id="C08_R3_right_slower",
        route_id="R3_right_turn",
        behavior="slower",
        person_speed=0.20,
        init_dist_m=1.65,
        max_sim_sec=120.0,
        description="Ngoặt phải gate_b2->checkin, khách đi chậm (0.20 m/s) gần ngưỡng 2.0-2.5m",
    ),
    ScenarioCombo(
        combo_id="C09_R4_sturn_mid_lateral",
        route_id="R4_s_turn_lr",
        behavior="mid_turn_lateral",
        person_speed=0.31,
        swerve_amp_m=0.42,
        swerve_freq_hz=0.13,
        max_sim_sec=125.0,
        description="Tuyến chữ S checkin->gate_b1, khách di chuyển ngang (±0.42m)",
    ),
    ScenarioCombo(
        combo_id="C10_R5_multi_alcove_slower",
        route_id="R5_multi_turn_alcove",
        behavior="slower",
        person_speed=0.22,
        init_dist_m=1.55,
        lat_bias_m=0.35,
        max_sim_sec=130.0,
        description="2 góc cua ~90° liên tiếp L->R (waypoint khảo sát), khách đi chậm (0.22 m/s) + lệch nhẹ",
    ),
    ScenarioCombo(
        combo_id="C11_R6_narrow_pre_offset",
        route_id="R6_narrow_turn",
        behavior="pre_turn_offset",
        person_speed=0.30,
        lat_bias_m=0.48,
        max_sim_sec=85.0,
        description="Góc cua hành lang hẹp baggage->food_court, khách lệch ngang (+0.48m)",
    ),
    ScenarioCombo(
        combo_id="C12_R6_narrow_noisy_drop",
        route_id="R6_narrow_turn",
        behavior="noisy_drop",
        person_speed=0.29,
        swerve_amp_m=0.30,
        swerve_freq_hz=0.15,
        noise_depth_std=0.05,
        noise_offset_std=0.04,
        frame_drop_prob=0.025,
        invalid_obs_prob=0.015,
        max_sim_sec=85.0,
        description="Góc cua hành lang hẹp baggage->food_court, nhiễu đo + rơi khung 2.5% + depth lỗi 1.5%",
    ),
]

COMBO_MAP: Dict[str, ScenarioCombo] = {c.combo_id: c for c in COMBOS}

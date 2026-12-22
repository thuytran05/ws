"""Regression tests for real-map catalog places.json (22_10_c7), isolation from places_sim.json, and NLU resolution."""

import json
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

from airport_robot_voice.nlu import NluEngine


PLACES_REAL_PATH = Path("/home/ws/src/airport_robot_voice/config/places.json")
PLACES_SIM_PATH = Path("/home/ws/src/airport_robot_voice/config/places_sim.json")
INTENTS_PATH = Path("/home/ws/src/airport_robot_voice/config/intents.json")
MAP_YAML_PATH = Path("/home/ws/src/linorobot2/linorobot2_navigation/maps/22_10_c7.yaml")


def test_places_22_10_c7_schema_and_isolation():
    assert PLACES_REAL_PATH.is_file()
    assert PLACES_SIM_PATH.is_file()
    real_data = json.loads(PLACES_REAL_PATH.read_text(encoding="utf-8"))
    sim_data = json.loads(PLACES_SIM_PATH.read_text(encoding="utf-8"))

    assert real_data["map_id"] == "22_10_c7"
    assert set(real_data["places"].keys()) == {
        "info_desk", "checkin", "gate_b1", "gate_b2", "gate_b3",
        "toilet_1", "toilet_2", "food_court", "baggage", "security",
    }
    # Category toilet must exist with shortest_path and both confirmed restrooms
    categories = real_data.get("categories", {})
    assert "toilet" in categories
    toilet_cat = categories["toilet"]
    assert toilet_cat["enabled"] is True
    assert toilet_cat["policy"] == "shortest_path"
    assert toilet_cat["members"] == ["toilet_1", "toilet_2"]
    assert {"nhà vệ sinh", "toilet", "wc", "restroom"}.issubset(set(toilet_cat["aliases"]))
    # Ensure simulation places_sim.json was not overwritten
    assert sim_data.get("map_id") != "22_10_c7"
    assert sim_data["places"]["info_desk"]["x"] != real_data["places"]["info_desk"]["x"]

    for pid, place in real_data["places"].items():
        assert place["enabled"] is True
        assert place["frame_id"] == "map"
        assert isinstance(place["x"], (int, float))
        assert isinstance(place["y"], (int, float))
        assert isinstance(place["yaw"], (int, float))
        assert len(place["aliases"]) >= 3


def test_places_22_10_c7_occupancy_and_clearance():
    meta = yaml.safe_load(MAP_YAML_PATH.read_text())
    pgm_path = MAP_YAML_PATH.parent / meta["image"]
    img = cv2.imread(str(pgm_path), cv2.IMREAD_UNCHANGED)
    h, w = img.shape[:2]
    res = float(meta["resolution"])
    ox, oy, _ = [float(v) for v in meta["origin"]]
    negate = int(meta.get("negate", 0))
    p = (img.astype(np.float32) / 255.0) if negate else ((255.0 - img.astype(np.float32)) / 255.0)
    free = p < float(meta["free_thresh"])
    dist_free_m = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * res

    real_data = json.loads(PLACES_REAL_PATH.read_text(encoding="utf-8"))
    for pid, place in real_data["places"].items():
        u = int(round((place["x"] - ox) / res))
        v = int(round(h - 1 - (place["y"] - oy) / res))
        assert 0 <= u < w and 0 <= v < h, f"{pid} out of bounds"
        assert bool(free[v, u]) is True, f"{pid} not in free space"
        assert dist_free_m[v, u] >= 0.55, f"{pid} clearance {dist_free_m[v, u]:.3f}m < 0.55m"


def test_places_22_10_c7_nlu_resolution_no_ambiguity():
    clf = NluEngine(intents_file=str(INTENTS_PATH), places_file=str(PLACES_REAL_PATH))

    direct_cases = [
        ("Dẫn tôi đến cổng B1.", "gate_b1"),
        ("Cho tôi đến cổng B2.", "gate_b2"),
        ("Tôi muốn đến cổng B3.", "gate_b3"),
        ("Dẫn tôi đến quầy thông tin.", "info_desk"),
        ("Tôi muốn làm thủ tục.", "checkin"),
        ("Nộp hành lý ký gửi ở chỗ nào?", "checkin"),
        ("Đưa tôi đến nhà vệ sinh 1.", "toilet_1"),
        ("Toilet 1 ở đâu?", "toilet_1"),
        ("Dẫn tôi đến nhà vệ sinh, cụ thể là nhà vệ sinh 1.", "toilet_1"),
        ("Đưa tôi đến nhà vệ sinh 2.", "toilet_2"),
        ("Toilet 2 ở đâu?", "toilet_2"),
        ("Nhà vệ sinh hai ở đâu?", "toilet_2"),
        ("Khu ăn uống ở đâu?", "food_court"),
        ("Đưa tôi đi ăn uống.", "food_court"),
        ("Băng chuyền hành lý ở đâu?", "baggage"),
        ("Dẫn tôi đến băng chuyền.", "baggage"),
        ("Cửa an ninh ở đâu?", "security"),
        ("Soi chiếu an ninh ở đâu?", "security"),
    ]
    for utterance, expected_pid in direct_cases:
        res = clf.process(utterance)
        assert res["action"] == "navigate", f"Unexpected action for '{utterance}': {res}"
        assert res.get("target") == expected_pid, f"Expected {expected_pid} for '{utterance}', got {res}"
        assert res.get("selection_policy") == "direct"
        assert res.get("is_valid_target") is True

    group_cases = [
        "Đưa tôi đến nhà vệ sinh.",
        "Nhà vệ sinh ở đâu?",
        "WC ở đâu?",
        "Restroom ở đâu?",
        "Phòng vệ sinh gần nhất.",
    ]
    for utterance in group_cases:
        res = clf.process(utterance)
        assert res["action"] == "navigate", f"Unexpected action for '{utterance}': {res}"
        assert res.get("target") is None, f"Expected group resolution (target=None) for '{utterance}', got {res}"
        assert res.get("category") == "toilet", f"Expected category='toilet' for '{utterance}', got {res}"
        assert res.get("selection_policy") == "shortest_path", f"Expected shortest_path for '{utterance}', got {res}"
        assert res.get("is_valid_target") is True

    # Multi-target ambiguity
    for amb_q in [
        "Dẫn tôi đến nhà vệ sinh 1 hay nhà vệ sinh 2?",
        "Dẫn tôi đến khu ăn uống và cửa an ninh.",
    ]:
        res = clf.process(amb_q)
        assert res["intent"] == "ambiguous_target", f"Expected ambiguous_target for '{amb_q}', got {res}"
        assert res["action"] is None

    # Places not present on 22_10_c7 must return place_not_found
    for missing_q in ["Cây ATM ở đâu?", "Về trạm sạc đi.", "Dẫn tôi đến cổng A3."]:
        res = clf.process(missing_q)
        assert res["intent"] == "place_not_found", f"Expected place_not_found for '{missing_q}', got {res}"
        assert res["action"] is None

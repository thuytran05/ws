"""Regression tests for D2C alignment_policy ('strict' vs 'operator_accepted')."""

import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo

from person_tracking.debug_visualization import DebugOverlayContext, _draw_status_banner
from person_tracking.multi_person_tracker import MultiPersonObservation, MultiPersonTracker, PersonDetection
from person_tracking.source_adapters import DataQuality, LiveAstraAdapter, ObservationFrame


def _make_info(w=640, h=480, fx=525.0):
    info = CameraInfo()
    info.width = w
    info.height = h
    info.k = [fx, 0.0, w / 2.0, 0.0, fx, h / 2.0, 0.0, 0.0, 1.0]
    return info


def test_live_astra_adapter_strict_vs_operator_accepted():
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    depth = np.full((480, 640), 1500, dtype=np.uint16)
    info = _make_info()

    # 1. Default strict mode -> UNVERIFIED_ALIGNMENT
    strict_ad = LiveAstraAdapter(require_hardware_alignment_proof=True)
    f_strict = strict_ad.process_messages(
        rgb_img=rgb, rgb_header_stamp=(1000, 0), rgb_frame_id="cam",
        depth_img=depth, depth_header_stamp=(1000, 0), depth_frame_id="cam",
        depth_encoding="16UC1", camera_info=info, current_time_sec=1000.0,
    )
    assert f_strict.data_quality == DataQuality.UNVERIFIED_ALIGNMENT.value
    assert f_strict.has_depth is True

    # 2. Operator accepted mode -> OPERATOR_ACCEPTED_ALIGNMENT when all checks pass
    op_ad = LiveAstraAdapter(require_hardware_alignment_proof=True, alignment_policy="operator_accepted")
    f_op = op_ad.process_messages(
        rgb_img=rgb, rgb_header_stamp=(1000, 0), rgb_frame_id="cam",
        depth_img=depth, depth_header_stamp=(1000, 0), depth_frame_id="cam",
        depth_encoding="16UC1", camera_info=info, current_time_sec=1000.0,
    )
    assert f_op.data_quality == DataQuality.OPERATOR_ACCEPTED_ALIGNMENT.value
    assert f_op.has_depth is True

    # 3. Operator accepted mode STILL rejects bad frame_id, dimensions, camera_info, depth encoding, missing depth
    f_fid = op_ad.process_messages(
        rgb_img=rgb, rgb_header_stamp=(1001, 0), rgb_frame_id="rgb_link",
        depth_img=depth, depth_header_stamp=(1001, 0), depth_frame_id="depth_link",
        depth_encoding="16UC1", camera_info=info, current_time_sec=1001.0,
    )
    assert f_fid.data_quality == DataQuality.FRAME_ID_MISMATCH.value

    f_dim = op_ad.process_messages(
        rgb_img=rgb, rgb_header_stamp=(1002, 0), rgb_frame_id="cam",
        depth_img=np.full((240, 320), 1500, dtype=np.uint16), depth_header_stamp=(1002, 0), depth_frame_id="cam",
        depth_encoding="16UC1", camera_info=info, current_time_sec=1002.0,
    )
    assert f_dim.data_quality == DataQuality.DIMENSION_MISMATCH.value

    f_noinfo = op_ad.process_messages(
        rgb_img=rgb, rgb_header_stamp=(1003, 0), rgb_frame_id="cam",
        depth_img=depth, depth_header_stamp=(1003, 0), depth_frame_id="cam",
        depth_encoding="16UC1", camera_info=None, current_time_sec=1003.0,
    )
    assert f_noinfo.data_quality == DataQuality.DEGRADED_NO_INFO.value

    f_badenc = op_ad.process_messages(
        rgb_img=rgb, rgb_header_stamp=(1004, 0), rgb_frame_id="cam",
        depth_img=depth, depth_header_stamp=(1004, 0), depth_frame_id="cam",
        depth_encoding="8UC1", camera_info=info, current_time_sec=1004.0,
    )
    assert f_badenc.data_quality == DataQuality.INVALID_DEPTH.value

    f_nodepth = op_ad.process_messages(
        rgb_img=rgb, rgb_header_stamp=(1005, 0), rgb_frame_id="cam",
        depth_img=None, depth_header_stamp=None, depth_frame_id=None,
        depth_encoding=None, camera_info=info, current_time_sec=1005.0,
    )
    assert f_nodepth.data_quality == DataQuality.RGB_ONLY.value

    # 4. Invalid policy raises ValueError
    with pytest.raises(ValueError):
        LiveAstraAdapter(alignment_policy="bypass_everything")


def test_tracker_depth_valid_under_operator_accepted_and_strict():
    tracker = MultiPersonTracker.__new__(MultiPersonTracker)
    tracker.min_depth_m = 0.6
    tracker.max_depth_m = 5.0
    box = [200.0, 100.0, 400.0, 400.0]

    def make_frame(dq, dval=1.5):
        return ObservationFrame(
            rgb=np.zeros((480, 640, 3), dtype=np.uint8),
            depth=np.full((480, 640), dval, dtype=np.float32),
            depth_raw=None,
            camera_info=_make_info(),
            stamp_sec=10,
            stamp_nanosec=0,
            receive_monotonic=1.0,
            frame_id="cam",
            source_mode="live_astra",
            data_quality=dq,
        )

    kps = [[300.0, 220.0, 0.95] for _ in range(17)]
    kps[5] = [250.0, 150.0, 0.95]
    kps[6] = [350.0, 150.0, 0.95]
    kps[11] = [255.0, 290.0, 0.95]
    kps[12] = [345.0, 290.0, 0.95]

    med_u, ok_u = tracker._measure_torso_depth(make_frame(DataQuality.UNVERIFIED_ALIGNMENT.value), box, kps, 480, 640)
    assert ok_u is False

    med_op, ok_op = tracker._measure_torso_depth(make_frame(DataQuality.OPERATOR_ACCEPTED_ALIGNMENT.value, 1.5), box, kps, 480, 640)
    assert ok_op is True
    assert med_op == pytest.approx(1.5, abs=1e-3)

    # Zero/invalid depth still fails even in OPERATOR_ACCEPTED_ALIGNMENT
    med_zero, ok_zero = tracker._measure_torso_depth(make_frame(DataQuality.OPERATOR_ACCEPTED_ALIGNMENT.value, 0.0), box, kps, 480, 640)
    assert ok_zero is False
    assert med_zero is None


def test_debug_visualization_d2c_labels():
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    for dq in (
        DataQuality.VALID_RGBD.value,
        DataQuality.OPERATOR_ACCEPTED_ALIGNMENT.value,
        DataQuality.UNVERIFIED_ALIGNMENT.value,
    ):
        obs = MultiPersonObservation(
            stamp_sec=1,
            stamp_nanosec=0,
            frame_id="cam",
            receive_monotonic_time=1.0,
            source_mode="live_astra",
            data_quality=dq,
            candidates=[PersonDetection(bbox_xyxy=[200.0, 100.0, 350.0, 400.0], confidence=0.9, keypoints=[], track_id=1)],
        )
        _draw_status_banner(img, obs, DebugOverlayContext())
        assert img.any()

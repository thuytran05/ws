"""Multi-person pose estimation and tracking using YOLO Pose + ByteTrack.

Phase 3 Perception Module:
- Ingests ObservationFrame from Phase 2 source adapters.
- Detects multiple persons and extracts 17 body keypoints.
- Tracks individuals using ByteTrack and outputs track IDs.
- Measures torso depth using MAD filter when depth data is valid.
- Flags tracking ambiguity, edge proximity, and lost tracks.
- Strictly perception-only: NO gesture locking, NO nearest selection, NO velocity control.
"""

import math
import os
import sys
import time
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import cv2
import numpy as np

# Inject .venv_yolo site-packages if available in Dev Container
_venv_site = '/home/ws/.venv_yolo/lib/python3.12/site-packages'
if os.path.isdir(_venv_site) and _venv_site not in sys.path:
    sys.path.insert(0, _venv_site)

try:
    import torch
    from ultralytics import YOLO
except ImportError as exc:
    YOLO = None
    torch = None

from person_tracking.source_adapters import ObservationFrame, compute_mad, DataQuality
from person_tracking.debug_visualization import DebugOverlayContext, DebugVisualizer
from person_tracking.rear_camera_geometry import (
    RearCameraGeometry,
    CameraIntrinsics,
    CameraMountTransform,
)


@dataclass
class PersonDetection:
    """Normalized representation of a single detected person candidate."""
    bbox_xyxy: List[float] = field(default_factory=list)  # [x1, y1, x2, y2] pixel coordinates
    confidence: float = 0.0
    keypoints: List[List[float]] = field(default_factory=list)  # 17 keypoints: [x, y, conf]
    track_id: Optional[int] = None  # None or -1 if unconfirmed
    is_confirmed: bool = False  # True if tracker assigned persistent positive ID
    is_ambiguous: bool = False  # True if overlapping bboxes or identity ambiguity
    torso_depth_m: Optional[float] = None
    depth_valid: bool = False  # True ONLY if alignment proven and torso polygon depth valid
    center_offset_x_norm: Optional[float] = None  # -1.0 (far left) to 1.0 (far right), None if invalid
    position_valid: bool = False  # True ONLY when both shoulders pass confidence & geometry checks
    position_error: str = ""
    shoulder_midpoint_px: Optional[List[float]] = None  # [u_c, v_c] midpoint of left & right shoulders
    torso_polygon_px: Optional[List[List[float]]] = None  # 4 vertices of shrunk torso polygon
    depth_error: str = ""
    depth_valid_ratio: Optional[float] = None
    depth_mad_m: Optional[float] = None
    near_edge: bool = False  # True if passenger has horizontal edge risk (OUT_OF_FOV risk)
    near_horizontal_edge: bool = False  # Explicit alias for horizontal edge risk
    bbox_clipped: bool = False  # True if bbox touches outer 8% margin on X or Y
    bearing_optical_rad: Optional[float] = None
    bearing_base_rad: Optional[float] = None
    position_base: Optional[List[float]] = None
    geometry_valid: bool = False
    geometry_source: str = "OPTICAL_ONLY"
    geometry_error: str = ""
    bbox: Optional[List[float]] = None  # Backward-compatibility alias

    def __post_init__(self):
        if not self.bbox_xyxy and self.bbox is not None:
            self.bbox_xyxy = self.bbox
        elif self.bbox is None and self.bbox_xyxy:
            self.bbox = self.bbox_xyxy


@dataclass
class MultiPersonObservation:
    """Perception output for a single video/sensor frame matching INTERFACES.md."""
    stamp_sec: int
    stamp_nanosec: int
    receive_monotonic_time: float
    frame_id: str
    source_mode: str
    data_quality: str
    source_session_id: str = ""
    candidates: List[PersonDetection] = field(default_factory=list)
    active_track_ids: List[int] = field(default_factory=list)
    lost_track_ids: List[int] = field(default_factory=list)
    processing_time_ms: float = 0.0
    device: str = "cpu"

    @property
    def persons(self) -> List[PersonDetection]:
        """Backward-compatibility alias for candidates."""
        return self.candidates

    @property
    def receive_monotonic(self) -> float:
        """Backward-compatibility alias for receive_monotonic_time."""
        return self.receive_monotonic_time


class MultiPersonTracker:
    """YOLO Pose + ByteTrack pipeline for multi-person perception."""

    def __init__(
        self,
        model_path: str = "/home/ws/yolo26n-pose.pt",
        device: Optional[str] = None,
        conf_threshold: float = 0.25,
        iou_threshold: float = 0.45,
        tracker_config: str = "bytetrack.yaml",
        edge_margin_ratio: float = 0.08,
        use_synthetic_mount: bool = False,
        min_depth_m: float = 0.6,
        max_depth_m: float = 5.0,
        keypoint_conf_threshold: float = 0.35,
        torso_shrink_ratio: float = 0.20,
        min_shoulder_span_px: float = 8.0,
        min_torso_area_px2: float = 100.0,
    ):
        self.model_path = model_path
        self.conf_threshold = conf_threshold
        self.iou_threshold = iou_threshold
        self.tracker_config = tracker_config
        self.edge_margin_ratio = edge_margin_ratio
        self.min_depth_m = float(min_depth_m)
        self.max_depth_m = float(max_depth_m)
        self.keypoint_conf_threshold = float(keypoint_conf_threshold)
        self.torso_shrink_ratio = max(0.0, min(0.5, float(torso_shrink_ratio)))
        self.min_shoulder_span_px = max(1.0, float(min_shoulder_span_px))
        self.min_torso_area_px2 = max(16.0, float(min_torso_area_px2))

        if torch is None or YOLO is None:
            raise RuntimeError(
                "Ultralytics and PyTorch are required for MultiPersonTracker. "
                "Ensure container has torch and ultralytics installed in .venv_yolo."
            )

        # Device selection: prefer cuda:0 if available and not explicitly overridden
        if device is None:
            self.device = "cuda:0" if torch.cuda.is_available() else "cpu"
        else:
            self.device = device

        if not os.path.isfile(self.model_path):
            raise FileNotFoundError(
                f"YOLO model checkpoint not found at: {self.model_path}"
            )

        try:
            self.model = YOLO(self.model_path)
            self.model.to(self.device)
        except Exception as exc:
            raise RuntimeError(f"Failed to load YOLO model from '{self.model_path}': {exc}")

        self.previous_track_ids = set()
        self.total_processed_frames = 0
        self.mock_backend_candidates: Optional[List[PersonDetection]] = None
        self.use_synthetic_mount = use_synthetic_mount
        self.geometry = RearCameraGeometry()
        self.mount_tf: Optional[CameraMountTransform] = (
            CameraMountTransform.create_synthetic_rear_mount() if use_synthetic_mount else None
        )
        self.visualizer = DebugVisualizer()

    def reset(self):
        """Reset tracker state on source switch, video loop, or stream reset."""
        self.previous_track_ids.clear()
        if hasattr(self.model, 'predictor') and self.model.predictor is not None:
            if hasattr(self.model.predictor, 'trackers'):
                for t in self.model.predictor.trackers:
                    if hasattr(t, 'reset'):
                        try:
                            t.reset()
                        except Exception:
                            pass
                self.model.predictor.trackers = []
        self.total_processed_frames = 0

    def process_frame(self, obs_frame: ObservationFrame) -> MultiPersonObservation:
        """Run pose inference and tracking on an ObservationFrame."""
        t_start = time.perf_counter()

        rgb = obs_frame.rgb
        h, w = rgb.shape[:2]

        detected_persons: List[PersonDetection] = []
        current_track_ids = set()

        if self.mock_backend_candidates is not None:
            # Deterministic / mock inference path using the exact same shoulder & torso measurement logic
            for cand in self.mock_backend_candidates:
                is_conf = cand.is_confirmed or (cand.track_id is not None and cand.track_id > 0)
                if is_conf and cand.track_id:
                    current_track_ids.add(cand.track_id)
                person = self._build_person_detection(
                    obs_frame=obs_frame,
                    box=cand.bbox_xyxy,
                    conf=cand.confidence,
                    kp_list=cand.keypoints,
                    track_id=cand.track_id,
                    is_confirmed=is_conf,
                    is_ambiguous=cand.is_ambiguous,
                    h=h,
                    w=w,
                    override_depth=cand.torso_depth_m,
                )
                detected_persons.append(person)
        else:
            # Run ByteTrack with Ultralytics
            results = self.model.track(
                source=rgb,
                persist=True,
                verbose=False,
                device=self.device,
                conf=self.conf_threshold,
                iou=self.iou_threshold,
                tracker=self.tracker_config,
            )

            if results and len(results) > 0:
                res = results[0]
                boxes = res.boxes
                keypoints_data = res.keypoints

                if boxes is not None and len(boxes) > 0:
                    xyxy_arr = boxes.xyxy.cpu().numpy()
                    conf_arr = boxes.conf.cpu().numpy()
                    ids_arr = boxes.id.cpu().numpy() if boxes.id is not None else None

                    kp_data = keypoints_data.data.cpu().numpy() if keypoints_data is not None else None

                    for i in range(len(boxes)):
                        box = xyxy_arr[i].tolist()
                        conf = float(conf_arr[i])

                        track_id = int(ids_arr[i]) if (ids_arr is not None and ids_arr[i] is not None) else None
                        is_confirmed = track_id is not None and track_id > 0
                        if is_confirmed:
                            current_track_ids.add(track_id)

                        kp_list = []
                        if kp_data is not None and i < len(kp_data):
                            kp_list = kp_data[i].tolist()  # 17x3

                        person = self._build_person_detection(
                            obs_frame=obs_frame,
                            box=box,
                            conf=conf,
                            kp_list=kp_list,
                            track_id=track_id,
                            is_confirmed=is_confirmed,
                            is_ambiguous=False,
                            h=h,
                            w=w,
                        )
                        detected_persons.append(person)

        # Detect spatial ambiguity (overlapping bboxes with IoU > 0.35)
        self._flag_ambiguities(detected_persons)

        # Detect lost tracks (tracks active previously but missing now)
        lost_track_ids = list(self.previous_track_ids - current_track_ids)
        active_track_ids = list(current_track_ids)
        self.previous_track_ids = current_track_ids

        t_elapsed = (time.perf_counter() - t_start) * 1000.0
        self.total_processed_frames += 1

        return MultiPersonObservation(
            stamp_sec=obs_frame.stamp_sec,
            stamp_nanosec=obs_frame.stamp_nanosec,
            receive_monotonic_time=obs_frame.receive_monotonic,
            frame_id=obs_frame.frame_id,
            source_mode=obs_frame.source_mode,
            source_session_id=getattr(obs_frame, 'source_session_id', ''),
            data_quality=obs_frame.data_quality,
            candidates=detected_persons,
            active_track_ids=active_track_ids,
            lost_track_ids=lost_track_ids,
            processing_time_ms=t_elapsed,
            device=self.device,
        )

    def _build_person_detection(
        self,
        obs_frame: ObservationFrame,
        box: List[float],
        conf: float,
        kp_list: List[List[float]],
        track_id: Optional[int],
        is_confirmed: bool,
        is_ambiguous: bool,
        h: int,
        w: int,
        override_depth: Optional[float] = None,
    ) -> PersonDetection:
        """Build a normalized PersonDetection using shoulder midpoint and torso polygon depth."""
        x1, y1, x2, y2 = box
        center_offset_norm, shoulder_mid, position_valid, position_error = (
            self._compute_shoulder_lateral_offset(kp_list, box, h, w)
        )
        near_edge, near_horiz, bbox_clipped = self._evaluate_edge_flags(
            x1, y1, x2, y2, w, h, center_offset_norm
        )
        torso_depth_m, depth_valid, torso_poly, depth_error, valid_ratio, mad_m = (
            self._measure_torso_depth_detailed(obs_frame, box, kp_list, h, w)
        )
        eff_depth = torso_depth_m if override_depth is None else override_depth

        intrinsics = CameraIntrinsics.from_camera_info(obs_frame.camera_info)
        geom_engine = getattr(self, 'geometry', None) or RearCameraGeometry()
        mount_tf = getattr(self, 'mount_tf', None)
        if position_valid and shoulder_mid is not None:
            geom = geom_engine.compute_geometry(
                u=shoulder_mid[0],
                v=shoulder_mid[1],
                torso_depth_m=eff_depth,
                depth_valid=depth_valid,
                intrinsics=intrinsics,
                mount_tf=mount_tf,
                frame_id=obs_frame.frame_id,
                image_width=w,
            )
            bearing_opt = geom.optical_bearing_rad
            bearing_base = geom.base_bearing_rad
            pos_base = geom.position_base
            geom_valid = geom.geometry_valid
            geom_src = geom.geometry_source
            geom_err = geom.error_reason
        else:
            bearing_opt = None
            bearing_base = None
            pos_base = None
            geom_valid = False
            geom_src = "OPTICAL_ONLY"
            geom_err = position_error or "INVALID_SHOULDER_POSITION"

        return PersonDetection(
            bbox_xyxy=box,
            confidence=conf,
            keypoints=kp_list,
            track_id=track_id,
            is_confirmed=is_confirmed,
            is_ambiguous=is_ambiguous,
            torso_depth_m=eff_depth,
            depth_valid=depth_valid,
            center_offset_x_norm=center_offset_norm,
            position_valid=position_valid,
            position_error=position_error,
            shoulder_midpoint_px=shoulder_mid,
            torso_polygon_px=torso_poly,
            depth_error=depth_error,
            depth_valid_ratio=valid_ratio,
            depth_mad_m=mad_m,
            near_edge=near_edge,
            near_horizontal_edge=near_horiz,
            bbox_clipped=bbox_clipped,
            bearing_optical_rad=bearing_opt,
            bearing_base_rad=bearing_base,
            position_base=pos_base,
            geometry_valid=geom_valid,
            geometry_source=geom_src,
            geometry_error=geom_err,
        )

    def _validate_keypoint(
        self,
        kp: Optional[List[float]],
        w: int,
        h: int,
    ) -> Tuple[Optional[Tuple[float, float]], str]:
        """Validate a single COCO keypoint [x, y, conf] for finiteness, confidence, and image bounds."""
        conf_thresh = float(getattr(self, "keypoint_conf_threshold", 0.35))
        if kp is None or len(kp) < 3:
            return None, "MISSING"
        kx, ky, kc = kp[0], kp[1], kp[2]
        for val in (kx, ky, kc):
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                return None, "NON_FINITE"
        if kc < conf_thresh:
            return None, "LOW_CONFIDENCE"
        if abs(kx) < 1e-3 and abs(ky) < 1e-3:
            return None, "ZERO_ORIGIN"
        if kx < 0.0 or kx >= float(w) or ky < 0.0 or ky >= float(h):
            return None, "OUT_OF_FRAME"
        return (float(kx), float(ky)), ""

    def _compute_shoulder_lateral_offset(
        self,
        keypoints: List[List[float]],
        box: List[float],
        h: int,
        w: int,
    ) -> Tuple[Optional[float], Optional[List[float]], bool, str]:
        """Compute normalized lateral offset e = 2 * u_c / W - 1 from COCO left/right shoulders (5, 6).

        Strictly NO bounding-box fallback and NO zero substitution when shoulders are invalid.
        """
        if w <= 0 or h <= 0:
            return None, None, False, "INVALID_IMAGE_DIMENSIONS"
        if not keypoints or len(keypoints) < 7:
            return None, None, False, "MISSING_SHOULDER_KEYPOINTS"

        ls, err_ls = self._validate_keypoint(keypoints[5], w, h)
        if ls is None:
            return None, None, False, f"LEFT_SHOULDER_{err_ls}"
        rs, err_rs = self._validate_keypoint(keypoints[6], w, h)
        if rs is None:
            return None, None, False, f"RIGHT_SHOULDER_{err_rs}"

        dx = rs[0] - ls[0]
        dy = rs[1] - ls[1]
        span = math.hypot(dx, dy)
        min_span = float(getattr(self, "min_shoulder_span_px", 8.0))
        if span < min_span or abs(dx) < max(4.0, 0.4 * min_span):
            return None, None, False, "INVALID_SHOULDER_SPAN"
        if abs(dy) > max(20.0, 1.5 * abs(dx)):
            return None, None, False, "INVALID_SHOULDER_TILT"

        if box and len(box) >= 4 and box[2] > box[0] and box[3] > box[1]:
            bx1, by1, bx2, by2 = float(box[0]), float(box[1]), float(box[2]), float(box[3])
            mx = max(12.0, 0.15 * (bx2 - bx1))
            my = max(12.0, 0.15 * (by2 - by1))
            for sx, sy in (ls, rs):
                if sx < bx1 - mx or sx > bx2 + mx or sy < by1 - my or sy > by2 + my:
                    return None, None, False, "SHOULDER_OUTSIDE_BBOX"

        u_c = 0.5 * (ls[0] + rs[0])
        v_c = 0.5 * (ls[1] + rs[1])
        e = float(np.clip((2.0 * u_c / float(w)) - 1.0, -1.0, 1.0))
        return e, [u_c, v_c], True, ""

    def _build_torso_polygon(
        self,
        keypoints: List[List[float]],
        h: int,
        w: int,
    ) -> Tuple[Optional[np.ndarray], str]:
        """Construct shrunk 4-point torso polygon from shoulders (5, 6) and hips (11, 12)."""
        if w <= 0 or h <= 0:
            return None, "INVALID_IMAGE_DIMENSIONS"
        if not keypoints or len(keypoints) < 13:
            return None, "MISSING_TORSO_KEYPOINTS"

        ls, err = self._validate_keypoint(keypoints[5], w, h)
        if ls is None:
            return None, f"TORSO_LEFT_SHOULDER_{err}"
        rs, err = self._validate_keypoint(keypoints[6], w, h)
        if rs is None:
            return None, f"TORSO_RIGHT_SHOULDER_{err}"
        lh, err = self._validate_keypoint(keypoints[11], w, h)
        if lh is None:
            return None, f"TORSO_LEFT_HIP_{err}"
        rh, err = self._validate_keypoint(keypoints[12], w, h)
        if rh is None:
            return None, f"TORSO_RIGHT_HIP_{err}"

        sh_mid_y = 0.5 * (ls[1] + rs[1])
        hip_mid_y = 0.5 * (lh[1] + rh[1])
        if (hip_mid_y - sh_mid_y) < 10.0:
            return None, "INVALID_TORSO_GEOMETRY"

        # Ensure non-self-intersecting quadrilateral order regardless of facing direction
        v_sh_x, v_sh_y = rs[0] - ls[0], rs[1] - ls[1]
        v_hip_x, v_hip_y = rh[0] - lh[0], rh[1] - lh[1]
        if (v_sh_x * v_hip_x + v_sh_y * v_hip_y) >= 0.0:
            raw_pts = np.array([ls, rs, rh, lh], dtype=np.float32)
        else:
            raw_pts = np.array([ls, rs, lh, rh], dtype=np.float32)

        # Strict quadrilateral geometry validation: min edge lengths, no self-intersection, strictly convex
        min_edge_px = 4.0
        for idx in range(4):
            p_a = raw_pts[idx]
            p_b = raw_pts[(idx + 1) % 4]
            if float(math.hypot(float(p_b[0] - p_a[0]), float(p_b[1] - p_a[1]))) < min_edge_px:
                return None, "DEGENERATE_TORSO_EDGE"

        cross_signs = []
        for idx in range(4):
            p0 = raw_pts[idx]
            p1 = raw_pts[(idx + 1) % 4]
            p2 = raw_pts[(idx + 2) % 4]
            e1x, e1y = float(p1[0] - p0[0]), float(p1[1] - p0[1])
            e2x, e2y = float(p2[0] - p1[0]), float(p2[1] - p1[1])
            cross_z = e1x * e2y - e1y * e2x
            if abs(cross_z) < 1e-2:
                return None, "COLLINEAR_TORSO_POLYGON"
            cross_signs.append(1 if cross_z > 0.0 else -1)
        if not (all(s > 0 for s in cross_signs) or all(s < 0 for s in cross_signs)):
            return None, "NON_CONVEX_OR_SELF_INTERSECTING_TORSO"

        shrink = max(0.0, min(0.5, float(getattr(self, "torso_shrink_ratio", 0.20))))
        centroid = np.mean(raw_pts, axis=0)
        shrunk = centroid + (1.0 - shrink) * (raw_pts - centroid)

        min_area = float(getattr(self, "min_torso_area_px2", 100.0))
        if float(cv2.contourArea(shrunk)) < min_area:
            return None, "DEGENERATE_TORSO_POLYGON"

        return shrunk, ""

    def _measure_torso_depth_detailed(
        self,
        obs_frame: ObservationFrame,
        box: List[float],
        keypoints: List[List[float]],
        h: int,
        w: int,
    ) -> Tuple[Optional[float], bool, Optional[List[List[float]]], str, Optional[float], Optional[float]]:
        """Extract optical-axis depth from shrunk 4-keypoint torso polygon with MAD filtering."""
        torso_poly, poly_err = self._build_torso_polygon(keypoints, h, w)
        poly_list = torso_poly.tolist() if torso_poly is not None else None
        if torso_poly is None:
            return None, False, None, poly_err, None, None

        if not obs_frame.has_depth or obs_frame.depth is None:
            return None, False, poly_list, "NO_DEPTH_STREAM", None, None

        depth_img = obs_frame.depth
        if depth_img.shape[0] != h or depth_img.shape[1] != w:
            return None, False, poly_list, "DEPTH_DIMENSION_MISMATCH", None, None

        poly_int = np.round(torso_poly).astype(np.int32)
        rx1 = max(0, int(poly_int[:, 0].min()))
        rx2 = min(w, int(poly_int[:, 0].max()) + 1)
        ry1 = max(0, int(poly_int[:, 1].min()))
        ry2 = min(h, int(poly_int[:, 1].max()) + 1)
        if rx2 <= rx1 or ry2 <= ry1:
            return None, False, poly_list, "EMPTY_TORSO_ROI", None, None

        mask = np.zeros((ry2 - ry1, rx2 - rx1), dtype=np.uint8)
        shifted = poly_int - np.array([[rx1, ry1]], dtype=np.int32)
        cv2.fillPoly(mask, [shifted], 1)

        poly_depth = depth_img[ry1:ry2, rx1:rx2][mask == 1]
        total_pixels = int(poly_depth.size)
        if total_pixels == 0:
            return None, False, poly_list, "EMPTY_TORSO_MASK", None, None

        min_d = float(getattr(self, "min_depth_m", 0.6))
        max_d = float(getattr(self, "max_depth_m", 5.0))
        valid_mask = np.isfinite(poly_depth) & (poly_depth >= min_d) & (poly_depth <= max_d)
        valid_pixels = poly_depth[valid_mask]

        valid_ratio = valid_pixels.size / float(total_pixels)
        if valid_ratio < 0.30 or valid_pixels.size < 15:
            return None, False, poly_list, "INSUFFICIENT_DEPTH_SAMPLES", valid_ratio, None

        median_d = float(np.median(valid_pixels))
        mad = compute_mad(valid_pixels, median_d)

        # Reject if dispersion MAD exceeds 0.25m (indicates noisy edge or reflection)
        if mad > 0.25:
            return None, False, poly_list, "HIGH_DEPTH_MAD", valid_ratio, mad

        alignment_proven = obs_frame.data_quality in (
            DataQuality.VALID_RGBD.value,
            DataQuality.OPERATOR_ACCEPTED_ALIGNMENT.value,
        )
        depth_valid = alignment_proven
        depth_err = "" if depth_valid else f"UNVERIFIED_ALIGNMENT_{obs_frame.data_quality}"
        return median_d, depth_valid, poly_list, depth_err, valid_ratio, mad

    def _measure_torso_depth(
        self,
        obs_frame: ObservationFrame,
        box: List[float],
        keypoints: List[List[float]],
        h: int,
        w: int,
    ) -> Tuple[Optional[float], bool]:
        """Extract optical-axis depth from shrunk 4-keypoint torso polygon using MAD filtering.

        Depth reliability constraint:
        - If obs_frame.data_quality in {VALID_RGBD, OPERATOR_ACCEPTED_ALIGNMENT}:
          depth_valid is True when polygon, sample ratio (>=30%, >=15px) and MAD (<=0.25m) pass.
        - If obs_frame.data_quality == UNVERIFIED_ALIGNMENT (or unverified/missing):
          torso_depth_m may contain raw measured depth for logging, but depth_valid MUST BE FALSE.
        """
        median_d, depth_valid, _, _, _, _ = self._measure_torso_depth_detailed(
            obs_frame, box, keypoints, h, w
        )
        return median_d, depth_valid

    def _evaluate_edge_flags(
        self,
        x1: float,
        y1: float,
        x2: float,
        y2: float,
        w: int,
        h: int,
        center_offset_norm: Optional[float],
        horizontal_offset_threshold: float = 0.70,
    ) -> Tuple[bool, bool, bool]:
        """Separate bbox clipping from horizontal edge risk.

        Returns (near_edge, near_horizontal_edge, bbox_clipped).
        When center_offset_norm is None (invalid shoulder observation), near_horizontal_edge is False.
        """
        mx = self.edge_margin_ratio * w
        my = self.edge_margin_ratio * h
        bbox_clipped = (x1 < mx or x2 > (w - mx) or y1 < my or y2 > (h - my))
        if center_offset_norm is None or not math.isfinite(center_offset_norm):
            return False, False, bbox_clipped
        near_horizontal_edge = (
            abs(center_offset_norm) > horizontal_offset_threshold
            or (center_offset_norm < -0.35 and x1 < mx)
            or (center_offset_norm > 0.35 and x2 > (w - mx))
        )
        return near_horizontal_edge, near_horizontal_edge, bbox_clipped

    def _flag_ambiguities(self, persons: List[PersonDetection]):
        """Check pairwise bbox IoU to detect crossing / occlusion ambiguities."""
        n = len(persons)
        for i in range(n):
            for j in range(i + 1, n):
                iou = self._compute_iou(persons[i].bbox, persons[j].bbox)
                if iou > 0.35:
                    persons[i].is_ambiguous = True
                    persons[j].is_ambiguous = True

    @staticmethod
    def _compute_iou(boxA: List[float], boxB: List[float]) -> float:
        xA = max(boxA[0], boxB[0])
        yA = max(boxA[1], boxB[1])
        xB = min(boxA[2], boxB[2])
        yB = min(boxA[3], boxB[3])

        interArea = max(0.0, xB - xA) * max(0.0, yB - yA)
        boxAArea = max(0.0, boxA[2] - boxA[0]) * max(0.0, boxA[3] - boxA[1])
        boxBArea = max(0.0, boxB[2] - boxB[0]) * max(0.0, boxB[3] - boxB[1])
        denom = boxAArea + boxBArea - interArea
        return interArea / denom if denom > 0 else 0.0

    def draw_debug_overlay(
        self,
        image: np.ndarray,
        observation: MultiPersonObservation,
        context: Optional[DebugOverlayContext] = None,
    ) -> np.ndarray:
        """Render bounding boxes, COCO 17 skeleton, IDs, depth, zones, and status banner."""
        if context is None:
            context = DebugOverlayContext(edge_margin_ratio=self.edge_margin_ratio)
        return self.visualizer.render(image, observation, context=context)

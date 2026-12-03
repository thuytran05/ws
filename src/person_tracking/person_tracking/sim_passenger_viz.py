#!/usr/bin/env python3
"""Visualizes simulated passenger in Gazebo (visual-only SDF) and RViz (/tracking/debug_markers)."""
import math
import subprocess
import threading
import time
from typing import Optional

from builtin_interfaces.msg import Time as RosTime
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

TAN_HALF_HFOV = math.tan(math.radians(30.0))

PASSENGER_SDF = """<?xml version='1.0'?>
<sdf version='1.8'>
  <model name='{name}'>
    <static>true</static>
    <link name='body_link'>
      <visual name='torso'>
        <pose>0 0 0.72 0 0 0</pose>
        <geometry><cylinder><radius>0.17</radius><length>0.90</length></cylinder></geometry>
        <material><ambient>1.0 0.45 0.0 1</ambient><diffuse>1.0 0.45 0.0 1</diffuse></material>
      </visual>
      <visual name='legs'>
        <pose>0 0 0.16 0 0 0</pose>
        <geometry><cylinder><radius>0.12</radius><length>0.32</length></cylinder></geometry>
        <material><ambient>0.15 0.25 0.65 1</ambient><diffuse>0.15 0.25 0.65 1</diffuse></material>
      </visual>
      <visual name='head'>
        <pose>0 0 1.32 0 0 0</pose>
        <geometry><sphere><radius>0.14</radius></sphere></geometry>
        <material><ambient>0.95 0.78 0.62 1</ambient><diffuse>0.95 0.78 0.62 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""


class GazeboPassengerVisual:
    """Non-blocking Gazebo Harmonic entity spawner, one-shot/continuous pose updater & pose reader."""

    def __init__(self, world_name: str = "turtlebot3_world", entity_name: str = "fake_passenger"):
        self.world_name = world_name
        self.entity_name = entity_name
        self._spawned = False
        self._target_pose: Optional[tuple] = None
        self._pending_set = False
        self._continuous = True
        self._want_visible = False
        self._observed_pose: Optional[tuple] = None
        self._lock = threading.Lock()
        self._stop = False
        self._worker = threading.Thread(target=self._loop, daemon=True)
        self._worker.start()

    def set_pose(self, x: float, y: float, yaw: float = 0.0, one_shot: bool = False):
        with self._lock:
            self._target_pose = (float(x), float(y), float(yaw))
            self._want_visible = True
            self._pending_set = True
            self._continuous = not one_shot
            if one_shot:
                self._observed_pose = (float(x), float(y))

    def has_pending_set(self) -> bool:
        with self._lock:
            return self._pending_set

    def get_pose(self) -> Optional[tuple]:
        with self._lock:
            return self._observed_pose

    def hide(self):
        with self._lock:
            self._want_visible = False
            self._pending_set = False
            self._observed_pose = None

    def close(self):
        self._stop = True
        self._remove_entity()

    def _spawn_entity(self, x: float, y: float, yaw: float):
        sdf = PASSENGER_SDF.format(name=self.entity_name).replace("\n", " ")
        req = f'sdf: "{sdf}", name: "{self.entity_name}", pose: {{position: {{x: {x:.3f}, y: {y:.3f}, z: 0.0}}, orientation: {{z: {math.sin(yaw/2):.4f}, w: {math.cos(yaw/2):.4f}}}}}'
        try:
            subprocess.run(
                ["gz", "service", "-s", f"/world/{self.world_name}/create",
                 "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
                 "--timeout", "800", "--req", req],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=1.5,
            )
            self._spawned = True
        except Exception:
            pass

    def _remove_entity(self):
        if not self._spawned:
            return
        try:
            subprocess.run(
                ["gz", "service", "-s", f"/world/{self.world_name}/remove",
                 "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
                 "--timeout", "500", "--req", f'name: "{self.entity_name}", type: MODEL'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=1.2,
            )
        except Exception:
            pass
        self._spawned = False

    def _set_pose_gz(self, x: float, y: float, yaw: float):
        req = f'name: "{self.entity_name}", position: {{x: {x:.3f}, y: {y:.3f}, z: 0.0}}, orientation: {{z: {math.sin(yaw/2):.4f}, w: {math.cos(yaw/2):.4f}}}'
        try:
            subprocess.run(
                ["gz", "service", "-s", f"/world/{self.world_name}/set_pose",
                 "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                 "--timeout", "250", "--req", req],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=0.6,
            )
        except Exception:
            pass

    def _poll_pose_gz(self) -> Optional[tuple]:
        try:
            out = subprocess.check_output(
                ["gz", "model", "-m", self.entity_name, "-p"],
                stderr=subprocess.DEVNULL, text=True, timeout=0.6,
            )
            # Parse XYZ line, e.g. "[x y z]"
            import re as _re
            m = _re.search(r"\[\s*([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s*\]", out)
            if m:
                return (float(m.group(1)), float(m.group(2)))
        except Exception:
            pass
        return None

    def _loop(self):
        while not self._stop:
            with self._lock:
                vis = self._want_visible
                pose = self._target_pose
                pend = self._pending_set
                cont = self._continuous
            if vis and pose is not None:
                if not self._spawned:
                    self._spawn_entity(*pose)
                    with self._lock:
                        self._pending_set = False
                elif pend or cont:
                    self._set_pose_gz(*pose)
                    with self._lock:
                        self._pending_set = False
                else:
                    obs = self._poll_pose_gz()
                    if obs is not None:
                        with self._lock:
                            if not self._pending_set:
                                self._observed_pose = obs
            elif not vis and self._spawned:
                self._remove_entity()
            time.sleep(0.12)


def build_debug_markers(
    stamp_msg,
    frame_id: str,
    rx: float,
    ry: float,
    ryaw: float,
    px: Optional[float],
    py: Optional[float],
    visible: bool,
    label: str,
    hand_raised: bool = False,
    cam_x_offset: float = -0.20,
    passenger_frame_id: Optional[str] = None,
) -> MarkerArray:
    """Build RViz markers: rear_camera & camera_fov rigidly in base_link; passenger & los_ray in passenger_frame_id."""
    arr = MarkerArray()
    p_frame = passenger_frame_id or frame_id

    # 1. Rear camera arrow rigidly attached to base_link (verified mount: x=-0.20m, y=0, z=0.35m, yaw=pi)
    m_cam = Marker()
    zero_stamp = RosTime(sec=0, nanosec=0)
    m_cam.header.frame_id = "base_link"
    m_cam.header.stamp = zero_stamp
    m_cam.frame_locked = True
    m_cam.ns = "rear_camera"
    m_cam.id = 0
    m_cam.type = Marker.ARROW
    m_cam.action = Marker.ADD
    m_cam.points = [
        Point(x=float(cam_x_offset), y=0.0, z=0.35),
        Point(x=float(cam_x_offset) - 0.45, y=0.0, z=0.35),
    ]
    m_cam.scale.x = 0.05
    m_cam.scale.y = 0.10
    m_cam.scale.z = 0.10
    m_cam.color = ColorRGBA(r=0.1, g=0.85, b=1.0, a=0.95)
    arr.markers.append(m_cam)

    # 2. Rear camera FOV cone rigidly attached to base_link (apex at x=-0.20, y=0, yaw=pi, +-30 deg)
    m_fov = Marker()
    m_fov.header.frame_id = "base_link"
    m_fov.header.stamp = zero_stamp
    m_fov.frame_locked = True
    m_fov.ns = "camera_fov"
    m_fov.id = 1
    m_fov.type = Marker.LINE_LIST
    m_fov.action = Marker.ADD
    m_fov.scale.x = 0.03
    fov_col = ColorRGBA(r=0.1, g=0.9, b=0.4, a=0.8) if visible else ColorRGBA(r=1.0, g=0.2, b=0.2, a=0.9)
    m_fov.color = fov_col
    for side in (-1.0, 1.0):
        ang = math.pi + side * math.radians(30.0)
        m_fov.points.append(Point(x=float(cam_x_offset), y=0.0, z=0.35))
        m_fov.points.append(Point(x=float(cam_x_offset) + 2.6 * math.cos(ang), y=2.6 * math.sin(ang), z=0.35))
    prev_pt = None
    for k in range(-6, 7):
        ang = math.pi + k * math.radians(5.0)
        pt = Point(x=float(cam_x_offset) + 2.6 * math.cos(ang), y=2.6 * math.sin(ang), z=0.35)
        if prev_pt is not None:
            m_fov.points.append(prev_pt)
            m_fov.points.append(pt)
        prev_pt = pt
    arr.markers.append(m_fov)

    # 3. Passenger & LOS ray in p_frame (both endpoints transformed into p_frame)
    if px is not None and py is not None:
        p_col = (
            ColorRGBA(r=1.0, g=0.65, b=0.0, a=0.95) if hand_raised
            else (ColorRGBA(r=0.1, g=0.85, b=0.2, a=0.95) if visible else ColorRGBA(r=0.95, g=0.15, b=0.15, a=0.95))
        )
        m_body = Marker()
        p_stamp = zero_stamp if p_frame != "map" else stamp_msg
        p_locked = (p_frame != "map")
        m_body.header.frame_id = p_frame
        m_body.header.stamp = p_stamp
        m_body.frame_locked = p_locked
        m_body.ns = "passenger"
        m_body.id = 2
        m_body.type = Marker.CYLINDER
        m_body.action = Marker.ADD
        m_body.pose.position.x = float(px)
        m_body.pose.position.y = float(py)
        m_body.pose.position.z = 0.55
        m_body.scale.x = 0.34
        m_body.scale.y = 0.34
        m_body.scale.z = 1.10
        m_body.color = p_col
        arr.markers.append(m_body)

        m_head = Marker()
        m_head.header.frame_id = p_frame
        m_head.header.stamp = p_stamp
        m_head.frame_locked = p_locked
        m_head.ns = "passenger"
        m_head.id = 3
        m_head.type = Marker.SPHERE
        m_head.action = Marker.ADD
        m_head.pose.position.x = float(px)
        m_head.pose.position.y = float(py)
        m_head.pose.position.z = 1.25
        m_head.scale.x = 0.26
        m_head.scale.y = 0.26
        m_head.scale.z = 0.26
        m_head.color = p_col
        arr.markers.append(m_head)

        m_txt = Marker()
        m_txt.header.frame_id = p_frame
        m_txt.header.stamp = p_stamp
        m_txt.frame_locked = p_locked
        m_txt.ns = "passenger"
        m_txt.id = 4
        m_txt.type = Marker.TEXT_VIEW_FACING
        m_txt.action = Marker.ADD
        m_txt.pose.position.x = float(px)
        m_txt.pose.position.y = float(py)
        m_txt.pose.position.z = 1.65
        m_txt.scale.z = 0.22
        m_txt.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        m_txt.text = label
        arr.markers.append(m_txt)

        if p_frame == "base_link":
            cx, cy = float(cam_x_offset), 0.0
        else:
            cx = rx + float(cam_x_offset) * math.cos(ryaw)
            cy = ry + float(cam_x_offset) * math.sin(ryaw)
        m_los = Marker()
        m_los.header.frame_id = p_frame
        m_los.header.stamp = p_stamp
        m_los.frame_locked = p_locked
        m_los.ns = "los_ray"
        m_los.id = 5
        m_los.type = Marker.LINE_LIST
        m_los.action = Marker.ADD
        m_los.scale.x = 0.03
        m_los.color = fov_col
        m_los.points = [Point(x=cx, y=cy, z=0.35), Point(x=float(px), y=float(py), z=0.80)]
        arr.markers.append(m_los)

    return arr

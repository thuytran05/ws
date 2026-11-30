#!/usr/bin/env python3
"""Part B.4 & B.5: Real Voice owning NavigateToPose in corridor_turns.sdf (ROS_DOMAIN_ID=45)."""
import argparse
import json
import os
import signal
import subprocess
import tempfile
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

from corridor_turn_benchmark import CorridorBenchmarkNode, wait_until


def run_rv_case(case_name: str):
    domain_id = os.environ.get("BENCH_ROS_DOMAIN_ID", "45")
    os.environ["ROS_DOMAIN_ID"] = domain_id
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = domain_id

    pkg_tracking = get_package_share_directory("person_tracking")
    world_path = os.path.join(pkg_tracking, "worlds", "corridor_turns.sdf")
    map_path = os.path.join(pkg_tracking, "maps", "corridor_turns.yaml")
    params_path = os.path.join(pkg_tracking, "config", "navigation_guard.yaml")

    places_tmp = tempfile.NamedTemporaryFile("w", suffix="_places_corridor.json", delete=False)
    json.dump({
        "places": {
            "corridor_right": {
                "name": "cổng phải",
                "desc": "Corridor right 90 deg",
                "aliases": ["cổng phải", "cong phai"],
                "category": "gate",
                "enabled": True,
                "x": 5.7,
                "y": -4.8,
                "yaw": -1.57,
                "frame_id": "map",
            },
            "corridor_left": {
                "name": "cổng trái",
                "desc": "Corridor left 90 deg",
                "aliases": ["cổng trái", "cong trai"],
                "category": "gate",
                "enabled": True,
                "x": 5.7,
                "y": 4.8,
                "yaw": 1.57,
                "frame_id": "map",
            }
        },
        "categories": {},
    }, places_tmp)
    places_tmp.close()

    launch_cmds = [
        subprocess.Popen(
            ["ros2", "launch", "person_tracking", "gazebo_sim_base.launch.py",
             f"world_path:={world_path}", "spawn_x:=0.0", "spawn_y:=0.0", "spawn_yaw:=0.0", "gui:=false"],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, preexec_fn=os.setsid,
        ),
        subprocess.Popen(
            ["ros2", "launch", "person_tracking", "escort_navigation_real.launch.py",
             "use_sim_time:=true", f"map:={map_path}", f"params_file:={params_path}"],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, preexec_fn=os.setsid,
        ),
        subprocess.Popen(
            ["ros2", "launch", "airport_robot_voice", "voice_system.launch.py",
             "use_sim_time:=true", "launch_stt:=false", "tts_engine:=log",
             "enable_escort:=true", f"places_file:={places_tmp.name}"],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, preexec_fn=os.setsid,
        ),
    ]
    pgids = [os.getpgid(p.pid) for p in launch_cmds]

    behavior = "stop_before_corner" if case_name == "stop_and_cancel" else "follow"
    rclpy.init()
    turn_dir = "right" if case_name == "right_follow" else "left"
    node = CorridorBenchmarkNode(turn_dir=turn_dir, behavior=behavior, control_mode=False)
    pub_ui = node.create_publisher(String, "/voice/ui_request", 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_t = threading.Thread(target=executor.spin, daemon=True)
    spin_t.start()

    try:
        assert wait_until(lambda: node.clock_sec > 1.0 and node.robot_pose is not None, timeout=45.0), "Gazebo timeout"
        for _ in range(3):
            node.publish_initial_pose()
            time.sleep(0.4)
        assert node.nav_client.wait_for_server(timeout_sec=25.0), "Nav2 timeout"
        time.sleep(2.5)

        node.person_enabled = True
        node.hand_raised = True
        assert wait_until(lambda: node.latest_session and node.latest_session.get("locked") is True
                          and node.latest_session.get("state") == "LOCKED_WAIT_DESTINATION", timeout=10.0)
        node.hand_raised = False
        node.mission_start_sim_t = node.clock_sec
        node.mission_active = True
        prev_n = len(node.nav_statuses)

        pub_ui.publish(String(data=json.dumps({
            "client_request_id": f"rv-{case_name}",
            "type": "text_nlu",
            "text": "Dẫn tôi tới cổng phải" if case_name == "right_follow" else "Dẫn tôi tới cổng trái",
        })))

        if case_name in ("left_follow", "right_follow"):
            assert wait_until(
                lambda: any(s.get("is_terminal") is True and s.get("status") == "SUCCEEDED" for s in node.nav_statuses[prev_n:]),
                timeout=75.0,
            ), f"RV left_follow failed: {node.nav_statuses[prev_n:]}"
            print(f"[RV {case_name}] PASS: SUCCEEDED (corner_passed={node.corner_passed_t is not None}, max_loss={node.max_loss_s:.2f}s)", flush=True)

        elif case_name == "stop_and_cancel":
            # Wait for DISTANCE_STOP_LATCHED while passenger is still visible
            assert wait_until(
                lambda: ("DISTANCE_STOP_LATCHED" in node.guard_reasons or node.guard_reasons.get("ESCORT_PREDICTIVE_FOV_WAIT", 0) >= 20) and node.safety_requests == [],
                timeout=40.0,
            ), f"Did not enter intentional wait (DISTANCE_STOP_LATCHED / ESCORT_PREDICTIVE_FOV_WAIT): {node.guard_reasons}"
            time.sleep(3.0)
            assert node.safety_requests == [], "Stopped-but-visible passenger must NOT trigger lost-passenger abort!"
            pub_ui.publish(String(data=json.dumps({
                "client_request_id": "rv-cancel-wait",
                "type": "cancel",
            })))
            assert wait_until(
                lambda: any(s.get("is_terminal") is True and s.get("status") == "CANCELED" for s in node.nav_statuses[prev_n:]),
                timeout=15.0,
            ), f"Voice cancel during wait failed: {node.nav_statuses[prev_n:]}"
            print(f"[RV stop_and_cancel] PASS: Intentional wait held without false abort, Voice canceled -> CANCELED", flush=True)

        elif case_name == "true_loss":
            assert wait_until(
                lambda: any(s.get("nav_event") == "NAVIGATION_STARTED" for s in node.nav_statuses[prev_n:]),
                timeout=15.0,
            ), "Goal did not start"
            time.sleep(4.0)
            node.person_enabled = False  # True passenger disappearance
            assert wait_until(
                lambda: len(node.safety_requests) > 0 and any(
                    s.get("is_terminal") is True and s.get("status") == "CANCELED" for s in node.nav_statuses[prev_n:]
                ),
                timeout=15.0,
            ), f"True loss abort failed: safety={node.safety_requests}, nav={node.nav_statuses[prev_n:]}"
            print(f"[RV true_loss] PASS: True passenger loss -> ABORT ({node.safety_requests[0]['reason_code']}) -> CANCELED", flush=True)
        node.mission_active = False
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        os.unlink(places_tmp.name)

        def _collect_descendants(roots):
            children = {}
            for entry in os.listdir("/proc"):
                if not entry.isdigit():
                    continue
                try:
                    with open(f"/proc/{entry}/status") as f:
                        for ln in f:
                            if ln.startswith("PPid:"):
                                pp = int(ln.split()[1])
                                children.setdefault(pp, []).append(int(entry))
                                break
                except Exception:
                    pass
            res, stack = [], list(roots)
            while stack:
                p = stack.pop()
                res.append(p)
                stack.extend(children.get(p, []))
            return res
        all_pids = _collect_descendants([pr.pid for pr in launch_cmds])
        for sig in (signal.SIGTERM, signal.SIGKILL):
            for pid in reversed(all_pids):
                try:
                    os.kill(pid, sig)
                except Exception:
                    pass
            for pgid in pgids:
                try:
                    os.killpg(pgid, sig)
                except Exception:
                    pass
            time.sleep(1.0)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", choices=["left_follow", "right_follow", "stop_and_cancel", "true_loss"], required=True)
    args = ap.parse_args()
    run_rv_case(args.case)

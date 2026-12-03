#!/usr/bin/env python3
"""Keyboard teleop for simulated passenger in world X/Y axes (publishes /sim/passenger_cmd_vel, never /cmd_vel)."""

import os
import select
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

if os.name == 'nt':
    import msvcrt
else:
    import termios
    import tty

HELP_MSG = """
==================================================
  PASSENGER TELEOP KEYBOARD (/sim/passenger_cmd_vel)
==================================================
  W / S : Di chuyển người theo trục +X / -X (world)
  A / D : Di chuyển người theo trục +Y / -Y (world)
  Space : Dừng ngay tại chỗ
  Q     : Thoát (Ctrl-C cũng dừng & giữ vị trí)

  Nhả phím > 0.25s -> người tự dừng và đứng yên.
==================================================
"""


def _read_key(settings, timeout_sec: float = 0.08) -> str:
    if os.name == 'nt':
        return msvcrt.getch().decode(errors='ignore') if msvcrt.kbhit() else ''
    tty.setraw(sys.stdin.fileno())
    try:
        rlist, _, _ = select.select([sys.stdin], [], [], timeout_sec)
        return sys.stdin.read(1) if rlist else ''
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


class PassengerTeleopNode(Node):
    def __init__(self):
        super().__init__('passenger_teleop_keyboard')
        self.declare_parameter('passenger_cmd_topic', '/sim/passenger_cmd_vel')
        self.declare_parameter('speed_mps', 0.45)
        self.declare_parameter('hold_timeout_sec', 0.25)

        self.topic = str(self.get_parameter('passenger_cmd_topic').value)
        self.speed_mps = float(self.get_parameter('speed_mps').value)
        self.hold_timeout_sec = float(self.get_parameter('hold_timeout_sec').value)
        self.pub = self.create_publisher(Twist, self.topic, 10)

    def publish_vel(self, vx: float, vy: float):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        self.pub.publish(msg)


def main(args=None):
    settings = None if os.name == 'nt' else termios.tcgetattr(sys.stdin)
    rclpy.init(args=args)
    node = PassengerTeleopNode()
    print(HELP_MSG, flush=True)
    print(f"Topic: {node.topic} | speed_mps={node.speed_mps:.2f} m/s", flush=True)

    last_key_mono = 0.0
    vx, vy = 0.0, 0.0
    try:
        while rclpy.ok():
            key = _read_key(settings, timeout_sec=0.08)
            now = time.monotonic()
            k = key.lower()
            if k == 'w':
                vx, vy = node.speed_mps, 0.0
                last_key_mono = now
            elif k == 's':
                vx, vy = -node.speed_mps, 0.0
                last_key_mono = now
            elif k == 'a':
                vx, vy = 0.0, node.speed_mps
                last_key_mono = now
            elif k == 'd':
                vx, vy = 0.0, -node.speed_mps
                last_key_mono = now
            elif key == ' ':
                vx, vy = 0.0, 0.0
                last_key_mono = 0.0
            elif k == 'q' or key == '\x03':
                break
            elif (now - last_key_mono) > node.hold_timeout_sec:
                vx, vy = 0.0, 0.0

            node.publish_vel(vx, vy)
            rclpy.spin_once(node, timeout_sec=0.0)
    except Exception as exc:
        print(f"passenger_teleop_keyboard error: {exc}", flush=True)
    finally:
        node.publish_vel(0.0, 0.0)
        if settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

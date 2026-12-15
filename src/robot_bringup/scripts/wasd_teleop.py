#!/usr/bin/env python3
"""Game-style WASD keyboard teleop for the differential base.

Run in a real terminal (needs a TTY):
    ros2 run robot_bringup wasd_teleop.py
"""

import os
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

HELP = """
 WASD 遥控
 ┌─────────┬──────────────────────────┐
 │ W / ↑    │ 前进                      │
 │ S / ↓    │ 后退                      │
 │ A / ←    │ 左转                      │
 │ D / →    │ 右转                      │
 │ Q        │ 左前弧线                   │
 │ E        │ 右前弧线                   │
 │ Space    │ 急停                      │
 │ Shift    │ 冲刺                      │
 │ Ctrl+C   │ 退出                      │
 └─────────┴──────────────────────────┘
 按住生效，松开约 0.5 秒后停车。遥控前请先停止导航任务。
"""


class KeyState:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.forward = 0.0
        self.turn = 0.0
        self.boost = False
        self.last_input = None

    def set(self, forward: float, turn: float, boost: bool) -> None:
        with self.lock:
            self.forward = forward
            self.turn = turn
            self.boost = boost
            self.last_input = time.monotonic()

    def get(self) -> tuple[float, float, bool] | None:
        with self.lock:
            if self.last_input is None:
                return None
            # Send one stop, then leave /cmd_vel to Nav2 while idle.
            if time.monotonic() - self.last_input >= 0.5 or (self.forward == 0 and self.turn == 0):
                self.last_input = None
                return 0.0, 0.0, False
            return self.forward, self.turn, self.boost


def apply_key(key: str, keys: KeyState) -> bool:
    boost = key.isupper() or "SHIFT" in key
    k = key.lower()
    if k == "w" or key == "UP":
        keys.set(1.0, 0.0, boost)
    elif k == "s" or key == "DOWN":
        keys.set(-1.0, 0.0, boost)
    elif k == "a" or key == "LEFT":
        keys.set(0.0, 1.0, boost)
    elif k == "d" or key == "RIGHT":
        keys.set(0.0, -1.0, boost)
    elif k == "q":
        keys.set(0.7, 0.6, boost)
    elif k == "e":
        keys.set(0.7, -0.6, boost)
    elif key in (" ", "SPACE") or k == "k":
        keys.set(0.0, 0.0, False)
    else:
        return False
    return True


class WasdTeleop(Node):
    def __init__(self, keys: KeyState) -> None:
        super().__init__("wasd_teleop")
        self.max_linear = self.declare_parameter("max_linear_speed", 0.6).value
        self.max_angular = self.declare_parameter("max_angular_speed", 1.5).value
        self.rate = self.declare_parameter("publish_rate", 20.0).value
        self.keys = keys
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.timer = self.create_timer(1.0 / self.rate, self.publish)
        self.get_logger().info("WASD teleop ready on /cmd_vel")

    def publish(self) -> None:
        command = self.keys.get()
        if command is None:
            return
        forward, turn, boost = command
        scale = 1.6 if boost else 1.0
        msg = Twist()
        msg.linear.x = max(-self.max_linear, min(self.max_linear, forward * self.max_linear * scale))
        msg.angular.z = max(
            -self.max_angular, min(self.max_angular, turn * self.max_angular * scale)
        )
        self.pub.publish(msg)


def read_keys(keys: KeyState) -> None:
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    try:
        while True:
            ready = select.select([sys.stdin], [], [], 0.05)[0]
            if not ready:
                continue
            data = os.read(fd, 16)
            if not data:
                continue
            if data == b"\x03":
                break
            # Arrow keys arrive as ESC [ A/B/C/D.
            if data.startswith(b"\x1b["):
                mapping = {b"A": "UP", b"B": "DOWN", b"C": "RIGHT", b"D": "LEFT"}
                arrow = mapping.get(data[2:3])
                if arrow:
                    apply_key(arrow, keys)
                continue
            key = data.decode(errors="ignore")
            # Ignore extra bytes from paste / mouse; take the last character.
            apply_key(key[-1], keys)
    except KeyboardInterrupt:
        pass
    finally:
        keys.set(0.0, 0.0, False)
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        os.write(1, b"\n")


def main() -> None:
    print(HELP)
    keys = KeyState()
    rclpy.init()
    node = WasdTeleop(keys)
    reader = threading.Thread(target=read_keys, args=(keys,), daemon=True)
    reader.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        keys.set(0.0, 0.0, False)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Print a one-shot startup summary for Gazebo / Nav2 / MuJoCo, then exit."""

import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry


def _has_node(node, keyword: str) -> bool:
    for name, _ns in node.get_node_names_and_namespaces():
        if keyword in name:
            return True
    return False


def main() -> None:
    rclpy.init()
    node = Node("startup_status")
    use_sim_time = node.get_parameter_or(
        "use_sim_time", Parameter("use_sim_time", value=True)
    ).value
    timeout = float(
        node.get_parameter_or("status_timeout", Parameter("status_timeout", value=40.0)).value
    )
    if use_sim_time:
        node.set_parameters([Parameter("use_sim_time", value=True)])

    odom_qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    box = {"odom": False}
    node.create_subscription(
        Odometry, "odom", lambda _msg: box.__setitem__("odom", True), odom_qos
    )
    bt_cli = node.create_client(GetState, "bt_navigator/get_state")

    state = {
        "gz": False,
        "nav2": False,
        "mujoco": False,
        "task": False,
    }
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if not state["gz"] and box["odom"]:
            state["gz"] = True
        if not state["mujoco"] and _has_node(node, "mujoco_viewer"):
            state["mujoco"] = True
        if not state["task"] and _has_node(node, "task_manager"):
            state["task"] = True
        if not state["nav2"] and bt_cli.service_is_ready():
            fut = bt_cli.call_async(GetState.Request())
            wait_end = time.monotonic() + 1.0
            while not fut.done() and time.monotonic() < wait_end:
                rclpy.spin_once(node, timeout_sec=0.1)
            if fut.done() and fut.result() is not None:
                if fut.result().current_state.label == "active":
                    state["nav2"] = True
        if all(state.values()):
            break

    def mark(ok: bool) -> str:
        return "成功" if ok else "未就绪"

    print("========== 启动状态 ==========")
    print(f"Gazebo 仿真 : {mark(state['gz'])}")
    print(f"Nav2 导航   : {mark(state['nav2'])}")
    print(f"MuJoCo 可视化: {mark(state['mujoco'])}")
    print(f"任务管理     : {mark(state['task'])}")
    if not state["nav2"]:
        print("             bt_navigator 未 active，导航目标会被拒")
    print("==============================")

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()

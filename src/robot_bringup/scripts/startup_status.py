#!/usr/bin/env python3
"""Print a one-shot startup summary for the enabled simulation components."""

import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry


def _has_node(node, keyword: str) -> bool:
    for name, _ns in node.get_node_names_and_namespaces():
        if keyword in name:
            return True
    return False


def _wait_summary(node: Node, timeout: float) -> dict:
    odom_qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    state = {"gz": False, "nav2": False, "task": False}
    if node.declare_parameter("mujoco", True).value:
        state["mujoco"] = False
    if node.declare_parameter("mapping", False).value:
        state["slam"] = False

        def on_map(msg: OccupancyGrid) -> None:
            state["slam"] = any(cell >= 0 for cell in msg.data)

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "map", on_map, map_qos)

    node.create_subscription(
        Odometry, "odom", lambda _msg: state.__setitem__("gz", True), odom_qos
    )
    bt_cli = node.create_client(GetState, "bt_navigator/get_state")

    nav_future = None
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if "mujoco" in state and not state["mujoco"] and _has_node(node, "mujoco_viewer"):
            state["mujoco"] = True
        if not state["task"] and _has_node(node, "task_manager"):
            state["task"] = True
        if not state["nav2"]:
            if nav_future is None and bt_cli.service_is_ready():
                nav_future = bt_cli.call_async(GetState.Request())
            if nav_future is not None and nav_future.done():
                try:
                    response = nav_future.result()
                except Exception:
                    response = None
                nav_future = None
                if response is not None and response.current_state.label == "active":
                    state["nav2"] = True
        if all(state.values()):
            break
    return state


def main() -> None:
    rclpy.init()
    node = Node("startup_status")
    state = None
    try:
        use_sim_time = node.get_parameter_or(
            "use_sim_time", Parameter("use_sim_time", value=True)
        ).value
        timeout = float(
            node.get_parameter_or("status_timeout", Parameter("status_timeout", value=40.0)).value
        )
        if use_sim_time:
            node.set_parameters([Parameter("use_sim_time", value=True)])
        state = _wait_summary(node, timeout)
    except KeyboardInterrupt:
        state = None
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()

    if state is None:
        return

    def mark(ok: bool) -> str:
        return "成功" if ok else "未就绪"

    print("========== 启动状态 ==========")
    print(f"Gazebo 仿真 : {mark(state['gz'])}")
    print(f"Nav2 导航   : {mark(state['nav2'])}")
    if "slam" in state:
        print(f"SLAM 建图   : {mark(state['slam'])}")
    if "mujoco" in state:
        print(f"MuJoCo 可视化: {mark(state['mujoco'])}")
    print(f"任务管理     : {mark(state['task'])}")
    if not state["nav2"]:
        print("             bt_navigator 未 active，导航目标会被拒")
    print("==============================")


if __name__ == "__main__":
    main()

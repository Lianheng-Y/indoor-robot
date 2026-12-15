#!/usr/bin/env python3
"""Print a one-shot startup summary for the enabled simulation components."""

import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry


def _wait_summary(node: Node, timeout: float) -> tuple[dict, str]:
    odom_qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    watched = {"task": "task_manager"}
    if node.declare_parameter("mujoco", True).value:
        watched["mujoco"] = "mujoco_viewer"
    if node.declare_parameter("rviz", False).value:
        watched["rviz"] = "rviz2"
    if node.declare_parameter("teleop", False).value:
        watched["teleop"] = "wasd_teleop"
    state = dict.fromkeys(["gz", "nav2", *watched], False)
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

    nav_status = None
    query_error = "未发现 /bt_navigator/get_state 服务"
    next_check = 0.0
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        now = time.monotonic()
        if now >= deadline:
            break
        if now < next_check:
            continue
        next_check = now + 0.5
        names = node.get_node_names()
        for key, name in watched.items():
            state[key] = name in names
        if not state["nav2"] and bt_cli.service_is_ready():
            # A lost startup request must not block all subsequent state checks.
            future = bt_cli.call_async(GetState.Request())
            rclpy.spin_until_future_complete(
                node, future, timeout_sec=min(1.0, deadline - now)
            )
            if not future.done():
                bt_cli.remove_pending_request(future)
                query_error = "/bt_navigator/get_state 查询超时"
            elif future.exception() is not None:
                query_error = f"查询 bt_navigator 失败，{future.exception()}"
            else:
                label = future.result().current_state.label
                state["nav2"] = label == "active"
                nav_status = "成功" if state["nav2"] else f"未就绪（bt_navigator 为 {label}）"
        if all(state.values()):
            break
    return state, nav_status or f"状态未知（{query_error}）"


def main() -> None:
    rclpy.init()
    node = Node("startup_status")
    state = None
    try:
        use_sim_time = node.get_parameter_or(
            "use_sim_time", Parameter("use_sim_time", value=True)
        ).value
        timeout = node.declare_parameter("status_timeout", 40.0).value
        if use_sim_time:
            node.set_parameters([Parameter("use_sim_time", value=True)])
        state, nav_status = _wait_summary(node, timeout)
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
    print(f"Nav2 导航   : {nav_status}")
    if "slam" in state:
        print(f"SLAM 建图   : {mark(state['slam'])}")
    if "mujoco" in state:
        print(f"MuJoCo 可视化: {mark(state['mujoco'])}")
    if "rviz" in state:
        print(f"RViz 可视化 : {mark(state['rviz'])}")
    if "teleop" in state:
        print(f"键盘遥控    : {mark(state['teleop'])}")
    print(f"任务管理     : {mark(state['task'])}")
    if not state["nav2"]:
        print("可复查：ros2 lifecycle get /bt_navigator")
    print("==============================")


if __name__ == "__main__":
    main()

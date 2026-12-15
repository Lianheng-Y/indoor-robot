"""Shut down Nav2 while Gazebo is still publishing /clock."""

import os
import signal
import subprocess
import sys

import rclpy
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.signals import SignalHandlerOptions


def shutdown_nav2(node, client):
    if not client.wait_for_service(timeout_sec=2.0):
        raise TimeoutError("未发现 Nav2 生命周期服务")
    request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=8.0)
    if not future.done():
        raise TimeoutError("等待 Nav2 关闭响应超时")
    if not future.result().success:
        raise RuntimeError("Nav2 返回关闭失败")


def run(command, node):
    # Start DDS discovery during bringup, not when the user presses Ctrl+C.
    client = node.create_client(ManageLifecycleNodes, "/lifecycle_manager_nav2/manage_nodes")
    # A terminal interrupt must not stop the clock or the bridge before Nav2.
    launch = subprocess.Popen(command, start_new_session=True)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        return launch.wait()
    except KeyboardInterrupt:
        print("[停止] 正在关闭导航...", flush=True)
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        try:
            shutdown_nav2(node, client)
        except Exception as exc:
            print(f"[WARN] Nav2 关闭请求失败（{exc}），继续停止仿真。", flush=True)
        finally:
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
        try:
            return launch.wait(timeout=18.0)
        except subprocess.TimeoutExpired:
            print("[WARN] 仿真未响应中断，升级为 SIGTERM。", flush=True)
            os.killpg(launch.pid, signal.SIGTERM)
            try:
                return launch.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                print("[WARN] 仿真仍未退出，升级为 SIGKILL。", flush=True)
                os.killpg(launch.pid, signal.SIGKILL)
                return launch.wait()


if __name__ == "__main__":
    with (
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO),
        rclpy.create_node("simulation_shutdown") as node,
    ):
        sys.exit(run(sys.argv[1:], node))

#!/usr/bin/env python3
"""Forward robot_interfaces/NavigateToPose goals to nav2_msgs/NavigateToPose.

task_manager speaks the project action; Nav2's BT navigator speaks nav2_msgs.
The two action types cannot share `/navigate_to_pose`, so this bridge owns
`/navigate_to_pose_robot` (server) and drives Nav2 on `/navigate_to_pose`.
Odom-frame goals are transformed into `map` before they reach Nav2.
"""

import threading

import rclpy
from rclpy.action import ActionClient, ActionServer
from rclpy.action.server import CancelResponse, ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose as Nav2Nav
from robot_interfaces.action import NavigateToPose as RobotNav
from tf2_geometry_msgs import do_transform_pose_stamped
from tf2_ros import Buffer, TransformListener
from tf2_ros import ConnectivityException, ExtrapolationException, LookupException


class Nav2PoseBridge(Node):
    def __init__(self) -> None:
        super().__init__("nav2_pose_bridge")
        self.declare_parameter("robot_action", "navigate_to_pose_robot")
        self.declare_parameter("nav2_action", "navigate_to_pose")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("default_frame", "odom")
        self._robot_action = self.get_parameter("robot_action").value
        self._nav2_action = self.get_parameter("nav2_action").value
        self._map_frame = self.get_parameter("map_frame").value
        self._default_frame = self.get_parameter("default_frame").value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._cb = ReentrantCallbackGroup()
        self._nav_lock = threading.Lock()
        self._nav_handle = None

        self._server = ActionServer(
            self,
            RobotNav,
            self._robot_action,
            execute_callback=self._execute,
            cancel_callback=self._cancel,
            callback_group=self._cb,
        )
        self._client = ActionClient(
            self, Nav2Nav, self._nav2_action, callback_group=self._cb
        )
        self.get_logger().info(
            f"bridging {self._robot_action} (robot_interfaces) -> "
            f"{self._nav2_action} (nav2_msgs)"
        )

    def _to_map(self, pose: PoseStamped) -> PoseStamped:
        frame = pose.header.frame_id or self._default_frame
        if frame == self._map_frame:
            return pose
        try:
            tf = self.tf_buffer.lookup_transform(
                self._map_frame, frame, Time(), Duration(seconds=0.2)
            )
            return do_transform_pose_stamped(pose, tf)
        except (LookupException, ConnectivityException, ExtrapolationException) as exc:
            self.get_logger().warning(
                f"TF {frame} -> {self._map_frame} failed ({exc}); assuming identity"
            )
            out = PoseStamped()
            out.header.frame_id = self._map_frame
            out.header.stamp = pose.header.stamp
            out.pose = pose.pose
            return out

    def _on_nav_feedback(self, goal_handle: ServerGoalHandle, msg) -> None:
        fb = msg.feedback
        out = RobotNav.Feedback()
        out.current_pose = getattr(fb, "current_pose", PoseStamped())
        out.remaining_distance = float(getattr(fb, "distance_remaining", 0.0))
        goal_handle.publish_feedback(out)

    def _cancel(self, goal_handle: ServerGoalHandle) -> CancelResponse:
        with self._nav_lock:
            handle = self._nav_handle
        if handle is not None:
            handle.cancel_goal_async()
        return CancelResponse.ACCEPT

    async def _execute(self, goal_handle: ServerGoalHandle) -> RobotNav.Result:
        result = RobotNav.Result()
        if not self._client.wait_for_server(timeout_sec=3.0):
            goal_handle.abort()
            result.success = False
            result.message = "nav2 navigate_to_pose server unavailable"
            self.get_logger().error(result.message)
            return result

        nav_goal = Nav2Nav.Goal()
        nav_goal.pose = self._to_map(goal_handle.request.target_pose)
        send_future = self._client.send_goal_async(
            nav_goal, feedback_callback=lambda msg, gh=goal_handle: self._on_nav_feedback(gh, msg)
        )
        response = await send_future
        if not response.accepted:
            goal_handle.abort()
            result.success = False
            result.message = "nav2 rejected the goal"
            self.get_logger().warning(result.message)
            return result

        with self._nav_lock:
            self._nav_handle = response
        try:
            nav_result = await response.get_result_async()
        finally:
            with self._nav_lock:
                self._nav_handle = None

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.success = False
            result.message = "canceled"
            return result

        if nav_result.status == GoalStatus.STATUS_SUCCEEDED:
            goal_handle.succeed()
            result.success = True
            result.message = "nav2 reached the goal"
        else:
            goal_handle.abort()
            result.success = False
            result.message = f"nav2 finished with status {nav_result.status}"
        return result


def main() -> None:
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Nav2PoseBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

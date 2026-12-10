#!/usr/bin/env python3
"""Relay RViz 2D Goal Pose (/goal_pose) to the point controller action."""

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from robot_interfaces.action import NavigateToPose


class GoalRelay(Node):
    def __init__(self) -> None:
        super().__init__("goal_relay")
        self.declare_parameter("goal_frame", "odom")
        self.frame = self.get_parameter("goal_frame").value
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.create_subscription(PoseStamped, "goal_pose", self.on_goal, 10)
        self.get_logger().info("Relaying /goal_pose to /navigate_to_pose")

    def on_goal(self, msg: PoseStamped) -> None:
        if msg.header.frame_id not in ("", self.frame):
            self.get_logger().warn(
                "Ignoring goal in '%s'; expected '%s'", msg.header.frame_id, self.frame
            )
            return
        if not self.client.wait_for_action_server(timeout_sec=0.5):
            self.get_logger().warn("navigate_to_pose unavailable")
            return
        goal = NavigateToPose.Goal()
        goal.target_pose = msg
        goal.target_pose.header.frame_id = self.frame
        self.client.send_goal_async(goal)
        self.get_logger().info(
            "Relayed goal (%.2f, %.2f)", msg.pose.position.x, msg.pose.position.y
        )


def main() -> None:
    rclpy.init()
    node = GoalRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError):
        # RuntimeError: rclpy may fail to take a message while the node is being torn down
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

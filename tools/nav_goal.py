#!/usr/bin/env python3
"""向 Nav2 发送一个导航目标：nav_goal.py X Y [YAW]

用法（先起 base_gazebo + nav2，然后）：
    python3 ~/tools/nav_goal.py 1.0 0.0
    python3 ~/tools/nav_goal.py 2.0 1.5 0.0

为什么不用 ros2 action send_goal 的内联 YAML：
    嵌套大括号多一个/少一个就整条命令语法错误（已经踩过一次），
    脚本传参更可靠，也能打进度。
"""

import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node

STATUS = {1: "ACCEPTED", 2: "EXECUTING", 3: "CANCELING", 4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}


def main():
    if len(sys.argv) < 3:
        print("用法: python3 nav_goal.py X Y [YAW]")
        return 1

    x = float(sys.argv[1])
    y = float(sys.argv[2])
    yaw = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0

    rclpy.init()
    node = Node("nav_goal_client")
    ac = ActionClient(node, NavigateToPose, "navigate_to_pose")

    print("等待 navigate_to_pose action server ...")
    if not ac.wait_for_server(timeout_sec=10.0):
        print("ERROR: action server 不在（Nav2 没起来或没激活）")
        node.destroy_node()
        rclpy.shutdown()
        return 2

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    goal.pose.pose.position.z = 0.0
    goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
    goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

    print("发送目标: x=%.2f y=%.2f yaw=%.2f rad" % (x, y, yaw))

    def on_feedback(msg):
        fb = msg.feedback
        print("  feedback: 剩余 %.2f m" % fb.distance_remaining, flush=True)

    send_future = ac.send_goal_async(goal, feedback_callback=on_feedback)
    rclpy.spin_until_future_complete(node, send_future)
    goal_handle = send_future.result()

    if goal_handle is None or not goal_handle.accepted:
        print("目标被拒绝")
        node.destroy_node()
        rclpy.shutdown()
        return 3

    print("目标已接受，等待结果 ...")
    result_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)
    status = result_future.result().status

    print("结果 status = %d (%s)" % (status, STATUS.get(status, "UNKNOWN")))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if status == 4 else 4


if __name__ == "__main__":
    sys.exit(main())

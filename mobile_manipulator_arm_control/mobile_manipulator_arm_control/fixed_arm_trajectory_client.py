#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""固定基座 UR5e 单关节轨迹 Action 客户端。

流程：
    1. 等待一帧包含全部六个受控关节的 /joint_states；
    2. 读取当前位置，只给目标关节叠加 delta_rad，其余关节保持当前值；
    3. 发送 FollowJointTrajectory Goal，执行期间打印 desired/actual/error；
    4. 打印 Goal 最终状态与 Result，然后退出。

设计要点：
    - 目标值来自实时 /joint_states，不使用硬编码姿态，避免再次构造 no-op；
    - 目标关节与关节名顺序固定，缺失任一关节则直接报错，不发 Goal；
    - 客户端侧对目标关节位置做一次绝对值上界自检，超界不发；
      该自检只是客户端防线，不能替代控制器侧校验。
"""

from __future__ import annotations

import math
import sys
import time
from typing import Dict, Optional

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

JOINT_ORDER = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

ACTION_NAME = "/joint_trajectory_controller/follow_joint_trajectory"
JOINT_STATES_TOPIC = "/joint_states"

TWO_PI = 2.0 * math.pi

GOAL_STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: "UNKNOWN",
    GoalStatus.STATUS_ACCEPTED: "ACCEPTED",
    GoalStatus.STATUS_EXECUTING: "EXECUTING",
    GoalStatus.STATUS_CANCELING: "CANCELING",
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
}


def format_vector(values) -> str:
    """把关节数组格式化为终端易读的一行。"""
    return "[" + ", ".join(f"{value:+.6f}" for value in values) + "]"


def duration_to_sec(duration: Duration) -> float:
    """builtin_interfaces/Duration -> 秒。"""
    return float(duration.sec) + float(duration.nanosec) * 1e-9


class FixedArmTrajectoryClient(Node):
    """单关节微位移 Action 客户端。"""

    def __init__(self) -> None:
        super().__init__("fixed_arm_trajectory_client")

        self.declare_parameter("delta_rad", 0.2)
        self.declare_parameter("duration_sec", 3.0)
        self.declare_parameter("target_joint", "shoulder_lift_joint")
        self.declare_parameter("max_abs_target_rad", TWO_PI)
        self.declare_parameter("joint_states_timeout_sec", 10.0)
        self.declare_parameter("server_timeout_sec", 10.0)
        self.declare_parameter("feedback_print_period_sec", 0.5)

        self._delta = float(self.get_parameter("delta_rad").value)
        self._duration = float(self.get_parameter("duration_sec").value)
        self._target_joint = str(self.get_parameter("target_joint").value)
        self._max_abs_target = float(self.get_parameter("max_abs_target_rad").value)
        self._joint_states_timeout = float(
            self.get_parameter("joint_states_timeout_sec").value
        )
        self._server_timeout = float(self.get_parameter("server_timeout_sec").value)
        self._feedback_print_period = float(
            self.get_parameter("feedback_print_period_sec").value
        )

        self._latest_positions: Optional[Dict[str, float]] = None
        self._last_feedback_print_t: Optional[float] = None
        self._feedback_count = 0

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)

        self._joint_states_sub = self.create_subscription(
            JointState, JOINT_STATES_TOPIC, self._on_joint_state, 10
        )
        self._action_client = ActionClient(
            self, FollowJointTrajectory, ACTION_NAME
        )

    # ------------------------------------------------------------------ 回调

    def _on_joint_state(self, msg: JointState) -> None:
        if not msg.name or not msg.position:
            return
        name_to_position = dict(zip(msg.name, msg.position))
        if any(name not in name_to_position for name in JOINT_ORDER):
            return
        self._latest_positions = {
            name: float(name_to_position[name]) for name in JOINT_ORDER
        }

    def _on_feedback(self, feedback_message) -> None:
        feedback = feedback_message.feedback
        self._feedback_count += 1

        try:
            index = list(feedback.joint_names).index(self._target_joint)
        except ValueError:
            index = None

        stamp = duration_to_sec(feedback.desired.time_from_start)
        if self._last_feedback_print_t is not None:
            if stamp - self._last_feedback_print_t < self._feedback_print_period:
                return
        self._last_feedback_print_t = stamp

        errors = [abs(value) for value in feedback.error.positions]
        max_abs_error = max(errors) if errors else float("nan")

        if index is None:
            self.get_logger().info(
                f"[反馈 #{self._feedback_count}] t={stamp:.3f}s "
                f"未找到 {self._target_joint} | max|error|={max_abs_error:.3e}"
            )
            return

        self.get_logger().info(
            f"[反馈 #{self._feedback_count}] t={stamp:.3f}s | "
            f"{self._target_joint}: "
            f"desired={feedback.desired.positions[index]:+.6f} "
            f"actual={feedback.actual.positions[index]:+.6f} "
            f"error={feedback.error.positions[index]:+.6e} | "
            f"max|error|={max_abs_error:.3e}"
        )

    # -------------------------------------------------------------- 等待工具

    def wait_for_joint_states(self) -> bool:
        self.get_logger().info(
            f"等待 {JOINT_STATES_TOPIC} 的完整六关节数据 ..."
        )
        deadline = time.monotonic() + self._joint_states_timeout
        while time.monotonic() < deadline and rclpy.ok():
            self._executor.spin_once(timeout_sec=0.1)
            if self._latest_positions is not None:
                return True
        return False

    def wait_for_action_server(self) -> bool:
        self.get_logger().info(f"等待 Action Server {ACTION_NAME} ...")
        deadline = time.monotonic() + self._server_timeout
        while time.monotonic() < deadline and rclpy.ok():
            if self._action_client.server_is_ready():
                return True
            self._executor.spin_once(timeout_sec=0.1)
        return False

    # ---------------------------------------------------------------- 主流程

    def run(self) -> int:
        if self._target_joint not in JOINT_ORDER:
            self.get_logger().error(
                f"target_joint='{self._target_joint}' 不在受控六关节中：{JOINT_ORDER}"
            )
            return 2

        if not self.wait_for_joint_states():
            self.get_logger().error(
                f"超时 {self._joint_states_timeout:.1f}s："
                f"未收到包含全部六关节的 {JOINT_STATES_TOPIC}"
            )
            return 3

        current = [self._latest_positions[name] for name in JOINT_ORDER]
        target = list(current)
        index = JOINT_ORDER.index(self._target_joint)
        target[index] = current[index] + self._delta

        if abs(target[index]) > self._max_abs_target:
            self.get_logger().error(
                f"目标 {self._target_joint}={target[index]:+.6f} rad "
                f"超出客户端自检上界 {self._max_abs_target:+.6f} rad，拒绝发送"
            )
            return 4

        self.get_logger().info("初始六关节 (rad): " + format_vector(current))
        self.get_logger().info("目标六关节 (rad): " + format_vector(target))
        self.get_logger().info(
            f"预期位移: {self._target_joint} "
            f"{current[index]:+.6f} -> {target[index]:+.6f} "
            f"(Δ={self._delta:+.6f} rad, time_from_start={self._duration:.1f}s)"
        )

        if not self.wait_for_action_server():
            self.get_logger().error(
                f"超时 {self._server_timeout:.1f}s："
                f"Action Server {ACTION_NAME} 不可用"
            )
            return 5

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINT_ORDER)
        point = JointTrajectoryPoint()
        point.positions = [float(value) for value in target]
        seconds = int(self._duration)
        nanoseconds = int(round((self._duration - seconds) * 1e9))
        point.time_from_start = Duration(sec=seconds, nanosec=nanoseconds)
        goal.trajectory.points = [point]

        self.get_logger().info("发送 Goal ...")
        send_future = self._action_client.send_goal_async(
            goal, feedback_callback=self._on_feedback
        )
        self._executor.spin_until_future_complete(send_future)

        try:
            goal_handle = send_future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"发送 Goal 失败: {exc}")
            return 6

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Goal 被拒绝（REJECTED），未进入执行阶段")
            return 7

        self.get_logger().info("Goal 已被接受（ACCEPTED），等待执行结果 ...")
        result_future = goal_handle.get_result_async()
        self._executor.spin_until_future_complete(result_future)

        try:
            wrapped_result = result_future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"获取 Goal 结果失败: {exc}")
            return 8

        status = wrapped_result.status
        result = wrapped_result.result
        status_name = GOAL_STATUS_NAMES.get(status, f"UNKNOWN({status})")

        self.get_logger().info(f"最终状态: {status_name}")
        self.get_logger().info(f"error_code: {result.error_code}")
        self.get_logger().info(f"error_string: {result.error_string}")

        if status == GoalStatus.STATUS_SUCCEEDED and result.error_code == 0:
            self.get_logger().info("轨迹执行成功")
            return 0

        self.get_logger().error("轨迹执行未成功")
        return 9


def main(argv=None) -> int:
    argv = sys.argv if argv is None else argv
    rclpy.init(args=argv)
    node = FixedArmTrajectoryClient()
    exit_code = 1
    try:
        exit_code = node.run()
    except KeyboardInterrupt:
        node.get_logger().warn("收到 Ctrl-C，提前退出")
        exit_code = 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用 MoveIt2 的 MoveGroup action 做一次关节空间目标的「规划 + 执行」。

与 fixed_arm_trajectory_client 的分工：
    - 前者自己构造轨迹点，直接发给 joint_trajectory_controller；
    - 本节点只给六关节目标约束，路径由 move_group 的规划器生成，
      再经 moveit_simple_controller_manager 下发执行。

本节点不涉及 IK：六个关节位置全部给定，属于关节空间目标。
"""

from __future__ import annotations

import sys
import time
from typing import Dict, Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    PlanningOptions,
)

JOINT_ORDER = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

MOVE_ACTION_NAME = "/move_action"

MOVEIT_ERROR_NAMES = {
    1: "SUCCESS",
    99999: "FAILURE",
    -1: "PLANNING_FAILED",
    -2: "INVALID_MOTION_PLAN",
    -3: "MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE",
    -4: "CONTROL_FAILED",
    -5: "UNABLE_TO_AQUIRE_SENSOR_DATA",
    -6: "TIMED_OUT",
    -7: "PREEMPTED",
    -10: "START_STATE_IN_COLLISION",
    -11: "START_STATE_VIOLATES_PATH_CONSTRAINTS",
    -12: "GOAL_IN_COLLISION",
    -13: "GOAL_VIOLATES_PATH_CONSTRAINTS",
    -14: "GOAL_CONSTRAINTS_VIOLATED",
    -15: "INVALID_GROUP_NAME",
    -16: "INVALID_GOAL_CONSTRAINTS",
    -17: "INVALID_ROBOT_STATE",
    -18: "INVALID_LINK_NAME",
    -21: "FRAME_TRANSFORM_FAILURE",
    -22: "COLLISION_CHECKING_UNAVAILABLE",
    -23: "ROBOT_STATE_STALE",
    -24: "SENSOR_INFO_STALE",
    -25: "COMMUNICATION_FAILURE",
    -26: "START_STATE_INVALID",
    -27: "GOAL_STATE_INVALID",
    -28: "UNRECOGNIZED_GOAL_TYPE",
    -29: "CRASH",
    -30: "ABORT",
    -31: "NO_IK_SOLUTION",
}


def format_vector(values) -> str:
    return "[" + ", ".join(f"{v:+.6f}" for v in values) + "]"


def duration_sec(time_from_start) -> float:
    return float(time_from_start.sec) + float(time_from_start.nanosec) * 1e-9


class MoveitPlanExecuteClient(Node):

    def __init__(self) -> None:
        super().__init__("moveit_plan_execute_client")

        self.declare_parameter("group_name", "ur_manipulator")
        self.declare_parameter("pipeline_id", "")
        self.declare_parameter("planner_id", "")
        self.declare_parameter("target_joint", "shoulder_lift_joint")
        self.declare_parameter("delta_rad", 0.2)
        self.declare_parameter("joint_tolerance", 0.01)
        self.declare_parameter("max_velocity_scaling_factor", 0.2)
        self.declare_parameter("max_acceleration_scaling_factor", 0.2)
        self.declare_parameter("allowed_planning_time", 5.0)
        self.declare_parameter("num_planning_attempts", 1)
        self.declare_parameter("plan_only", False)
        self.declare_parameter("joint_states_timeout_sec", 10.0)
        self.declare_parameter("server_timeout_sec", 10.0)
        self.declare_parameter("settle_sec", 0.5)

        self._group = str(self.get_parameter("group_name").value)
        self._target_joint = str(self.get_parameter("target_joint").value)
        self._delta = float(self.get_parameter("delta_rad").value)
        self._tolerance = float(self.get_parameter("joint_tolerance").value)
        self._vel_scale = float(
            self.get_parameter("max_velocity_scaling_factor").value
        )
        self._acc_scale = float(
            self.get_parameter("max_acceleration_scaling_factor").value
        )
        self._planning_time = float(self.get_parameter("allowed_planning_time").value)
        self._attempts = int(self.get_parameter("num_planning_attempts").value)
        self._plan_only = bool(self.get_parameter("plan_only").value)
        self._joint_timeout = float(
            self.get_parameter("joint_states_timeout_sec").value
        )
        self._server_timeout = float(self.get_parameter("server_timeout_sec").value)
        self._settle_sec = float(self.get_parameter("settle_sec").value)

        self._state: Optional[Dict[str, float]] = None
        self._last_feedback_state: Optional[str] = None
        self._feedback_count = 0

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)

        self._sub = self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10
        )
        self._client = ActionClient(self, MoveGroup, MOVE_ACTION_NAME)

    def _on_joint_state(self, msg: JointState) -> None:
        if not msg.name or not msg.position:
            return
        mapping = dict(zip(msg.name, msg.position))
        if any(name not in mapping for name in JOINT_ORDER):
            return
        self._state = {name: float(mapping[name]) for name in JOINT_ORDER}

    def _on_feedback(self, feedback_message) -> None:
        state = feedback_message.feedback.state
        self._feedback_count += 1
        if state != self._last_feedback_state:
            self._last_feedback_state = state
            self.get_logger().info(
                f"[反馈 #{self._feedback_count}] move_group state = {state}"
            )

    def _wait_for_joint_state(self) -> bool:
        self.get_logger().info("等待 /joint_states 的完整六关节数据 ...")
        deadline = time.monotonic() + self._joint_timeout
        while time.monotonic() < deadline and rclpy.ok():
            self._executor.spin_once(timeout_sec=0.1)
            if self._state is not None:
                return True
        return False

    def _wait_for_server(self) -> bool:
        self.get_logger().info(f"等待 Action Server {MOVE_ACTION_NAME} ...")
        deadline = time.monotonic() + self._server_timeout
        while time.monotonic() < deadline and rclpy.ok():
            if self._client.server_is_ready():
                return True
            self._executor.spin_once(timeout_sec=0.1)
        return False

    def _build_goal(self, target) -> MoveGroup.Goal:
        request = MotionPlanRequest()
        request.group_name = self._group
        request.num_planning_attempts = self._attempts
        request.allowed_planning_time = self._planning_time
        request.max_velocity_scaling_factor = self._vel_scale
        request.max_acceleration_scaling_factor = self._acc_scale
        request.pipeline_id = str(self.get_parameter("pipeline_id").value)
        request.planner_id = str(self.get_parameter("planner_id").value)

        constraints = Constraints()
        for name, value in zip(JOINT_ORDER, target):
            joint_constraint = JointConstraint()
            joint_constraint.joint_name = name
            joint_constraint.position = float(value)
            joint_constraint.tolerance_above = self._tolerance
            joint_constraint.tolerance_below = self._tolerance
            joint_constraint.weight = 1.0
            constraints.joint_constraints.append(joint_constraint)
        request.goal_constraints = [constraints]

        options = PlanningOptions()
        options.plan_only = self._plan_only
        options.look_around = False
        options.replan = False

        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options = options
        return goal

    def _read_settled_state(self) -> Optional[Dict[str, float]]:
        deadline = time.monotonic() + self._settle_sec
        latest = dict(self._state) if self._state else None
        while time.monotonic() < deadline and rclpy.ok():
            self._executor.spin_once(timeout_sec=0.05)
            if self._state is not None:
                latest = dict(self._state)
        return latest

    def run(self) -> int:
        if self._target_joint not in JOINT_ORDER:
            self.get_logger().error(
                f"target_joint='{self._target_joint}' 不在受控六关节中：{JOINT_ORDER}"
            )
            return 2

        if not self._wait_for_joint_state():
            self.get_logger().error("等待 /joint_states 超时")
            return 3

        current = [self._state[name] for name in JOINT_ORDER]
        target = list(current)
        index = JOINT_ORDER.index(self._target_joint)
        target[index] = current[index] + self._delta

        self.get_logger().info(f"规划组: {self._group}")
        self.get_logger().info("当前六关节 (rad): " + format_vector(current))
        self.get_logger().info("目标六关节 (rad): " + format_vector(target))
        self.get_logger().info(
            f"目标约束: {self._target_joint} {current[index]:+.6f} -> "
            f"{target[index]:+.6f} (±{self._tolerance} rad), "
            f"velocity_scale={self._vel_scale}, plan_only={self._plan_only}"
        )

        if not self._wait_for_server():
            self.get_logger().error(
                f"等待 Action Server {MOVE_ACTION_NAME} 超时"
            )
            return 4

        goal = self._build_goal(target)
        self.get_logger().info("发送 MoveGroup Goal（规划 + 执行）...")
        send_future = self._client.send_goal_async(
            goal, feedback_callback=self._on_feedback
        )
        self._executor.spin_until_future_complete(send_future)

        try:
            goal_handle = send_future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"发送 Goal 失败: {exc}")
            return 5

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("MoveGroup Goal 被拒绝")
            return 6

        self.get_logger().info("MoveGroup Goal 已接受，等待结果 ...")
        result_future = goal_handle.get_result_async()
        self._executor.spin_until_future_complete(result_future)

        try:
            wrapped = result_future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"获取结果失败: {exc}")
            return 7

        result = wrapped.result
        code = int(result.error_code.val)
        code_name = MOVEIT_ERROR_NAMES.get(code, f"UNKNOWN({code})")

        planned = result.planned_trajectory.joint_trajectory
        executed = result.executed_trajectory.joint_trajectory

        self.get_logger().info(f"error_code: {code} ({code_name})")
        self.get_logger().info(f"planning_time: {result.planning_time:.6f} s")
        self.get_logger().info(f"planned 轨迹点数: {len(planned.points)}")
        if planned.points:
            self.get_logger().info(
                f"planned 轨迹时长: {duration_sec(planned.points[-1].time_from_start):.6f} s"
            )
        self.get_logger().info(f"executed 轨迹点数: {len(executed.points)}")

        final = self._read_settled_state()
        if final is not None:
            final_vector = [final[name] for name in JOINT_ORDER]
            self.get_logger().info("执行后六关节 (rad): " + format_vector(final_vector))
            deviations = [abs(f - t) for f, t in zip(final_vector, target)]
            self.get_logger().info(
                "执行后与目标的最大偏差: "
                f"{max(deviations):.6e} rad "
                f"(关节 {JOINT_ORDER[deviations.index(max(deviations))]})"
            )
        else:
            self.get_logger().warn("执行后未取到 /joint_states，无法做终态核对")

        if code == 1:
            self.get_logger().info("MoveGroup 报告 SUCCESS")
            return 0

        self.get_logger().error("MoveGroup 未返回 SUCCESS")
        return 8


def main(argv=None) -> int:
    argv = sys.argv if argv is None else argv
    rclpy.init(args=argv)
    node = MoveitPlanExecuteClient()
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

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""给 tool0 一个六维位姿目标，经 IK + OMPL 规划并执行；可选在规划场景里加/删障碍物。

流程：
    1. 读 /joint_states 首帧，得到当前六关节；
    2. 只给 target_joint 加 delta_rad，得到「目标关节向量」；
    3. 用 /compute_fk 把目标关节向量换算成 tool0 在 base_link 下的位姿；
    4. 视 obstacle 参数，向 /apply_planning_scene 添加或移除一个立方体障碍物；
    5. 用该位姿构造 PositionConstraint + OrientationConstraint，发给 MoveGroup；
    6. 执行后用 tf2 读 tool0 的实际位姿，与目标位姿比位置/姿态误差。

为什么先用 FK 求位姿：随手给一个笛卡尔偏移可能根本不可达，失败原因会混进
NO_IK_SOLUTION；先用 FK 从一组已知可达的关节值换出位姿，保证至少存在一个 IK 解，
这样失败更可能是规划或碰撞问题。
"""

from __future__ import annotations

import math
import sys
import time
from typing import List, Optional

import rclpy
import tf2_ros
from geometry_msgs.msg import Pose
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    CollisionObject,
    Constraints,
    MotionPlanRequest,
    OrientationConstraint,
    PlanningOptions,
    PlanningScene,
    PositionConstraint,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPositionFK

JOINT_ORDER = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

MOVE_ACTION_NAME = "/move_action"
FK_SERVICE_NAME = "/compute_fk"
SCENE_SERVICE_NAME = "/apply_planning_scene"

MOVEIT_ERROR_NAMES = {
    0: "UNSET(0)",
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


def quat_to_rpy(quat) -> tuple:
    """四元数转 roll/pitch/yaw（rad）。"""
    x, y, z, w = quat.x, quat.y, quat.z, quat.w
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sin_pitch = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sin_pitch)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def quat_angle_between(a, b) -> float:
    """两个姿态之间的夹角（rad）。"""
    dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w
    dot = max(-1.0, min(1.0, abs(dot)))
    return 2.0 * math.acos(dot)


class PoseGoalClient(Node):

    def __init__(self) -> None:
        super().__init__("pose_goal_client")

        self.declare_parameter("group_name", "ur_manipulator")
        self.declare_parameter("target_joint", "shoulder_lift_joint")
        self.declare_parameter("delta_rad", 0.2)
        self.declare_parameter("position_tolerance", 0.01)
        self.declare_parameter("orientation_tolerance", 0.05)
        self.declare_parameter("max_velocity_scaling_factor", 0.2)
        self.declare_parameter("max_acceleration_scaling_factor", 0.2)
        self.declare_parameter("allowed_planning_time", 5.0)
        # 必须保持 1：num_planning_attempts > 1 时 MoveIt 会走 OMPL 的「多次尝试」分支，
        # 该分支只在成功时写 SUCCESS，失败时直接把 error_code 留在初始化的 FAILURE(99999)，
        # 不调用 logPlannerStatus，于是 GOAL_STATE_INVALID / TIMED_OUT / PLANNING_FAILED
        # 这些真实原因全部被吞掉，日志里也不会出现对应的 WARN。
        self.declare_parameter("num_planning_attempts", 1)
        self.declare_parameter("plan_only", False)
        self.declare_parameter("pipeline_id", "")
        self.declare_parameter("planner_id", "")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("tip_link", "tool0")
        self.declare_parameter("obstacle", "none")
        self.declare_parameter("obstacle_id", "stage1_goal_box")
        self.declare_parameter("obstacle_size", 0.10)
        self.declare_parameter("joint_states_timeout_sec", 10.0)
        self.declare_parameter("server_timeout_sec", 10.0)
        self.declare_parameter("fk_timeout_sec", 5.0)
        self.declare_parameter("scene_timeout_sec", 5.0)
        self.declare_parameter("settle_sec", 1.0)

        self._group = str(self.get_parameter("group_name").value)
        self._target_joint = str(self.get_parameter("target_joint").value)
        self._delta = float(self.get_parameter("delta_rad").value)
        self._position_tolerance = float(self.get_parameter("position_tolerance").value)
        self._orientation_tolerance = float(
            self.get_parameter("orientation_tolerance").value
        )
        self._vel_scale = float(self.get_parameter("max_velocity_scaling_factor").value)
        self._acc_scale = float(
            self.get_parameter("max_acceleration_scaling_factor").value
        )
        self._planning_time = float(self.get_parameter("allowed_planning_time").value)
        self._attempts = int(self.get_parameter("num_planning_attempts").value)
        self._plan_only = bool(self.get_parameter("plan_only").value)
        self._pipeline_id = str(self.get_parameter("pipeline_id").value)
        self._planner_id = str(self.get_parameter("planner_id").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._tip_link = str(self.get_parameter("tip_link").value)
        self._obstacle_mode = str(self.get_parameter("obstacle").value)
        self._obstacle_id = str(self.get_parameter("obstacle_id").value)
        self._obstacle_size = float(self.get_parameter("obstacle_size").value)
        self._joint_timeout = float(self.get_parameter("joint_states_timeout_sec").value)
        self._server_timeout = float(self.get_parameter("server_timeout_sec").value)
        self._fk_timeout = float(self.get_parameter("fk_timeout_sec").value)
        self._scene_timeout = float(self.get_parameter("scene_timeout_sec").value)
        self._settle_sec = float(self.get_parameter("settle_sec").value)

        self._state = None
        self._last_feedback_state = None
        self._feedback_count = 0

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)

        self._sub = self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10
        )
        self._client = ActionClient(self, MoveGroup, MOVE_ACTION_NAME)
        self._fk_client = self.create_client(GetPositionFK, FK_SERVICE_NAME)
        self._scene_client = self.create_client(ApplyPlanningScene, SCENE_SERVICE_NAME)

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

    # -------------------------------------------------------------- 回调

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

    # -------------------------------------------------------------- 工具

    def _spin_for(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and rclpy.ok():
            self._executor.spin_once(timeout_sec=0.05)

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

    def _call_fk(self, target_joints: List[float]) -> Optional[Pose]:
        if not self._fk_client.wait_for_service(timeout_sec=self._fk_timeout):
            self.get_logger().error(f"服务 {FK_SERVICE_NAME} 不可用")
            return None

        request = GetPositionFK.Request()
        request.header.frame_id = self._base_frame
        request.fk_link_names = [self._tip_link]
        request.robot_state.joint_state.name = list(JOINT_ORDER)
        request.robot_state.joint_state.position = [float(v) for v in target_joints]

        future = self._fk_client.call_async(request)
        self._executor.spin_until_future_complete(future, timeout_sec=self._fk_timeout)

        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"{FK_SERVICE_NAME} 调用异常: {exc}")
            return None

        if response is None:
            self.get_logger().error(f"{FK_SERVICE_NAME} 调用超时或无响应")
            return None

        code = int(response.error_code.val)
        if code != 1:
            self.get_logger().error(
                f"{FK_SERVICE_NAME} 返回 error_code={code} "
                f"({MOVEIT_ERROR_NAMES.get(code, 'UNKNOWN')})"
            )
            return None

        if not response.pose_stamped:
            self.get_logger().error(f"{FK_SERVICE_NAME} 未返回 {self._tip_link} 位姿")
            return None

        return response.pose_stamped[0].pose

    def _apply_obstacle(self, target_pose: Pose) -> bool:
        if self._obstacle_mode not in ("add", "remove"):
            return True

        if not self._scene_client.wait_for_service(timeout_sec=self._scene_timeout):
            self.get_logger().error(f"服务 {SCENE_SERVICE_NAME} 不可用")
            return False

        obj = CollisionObject()
        obj.header.frame_id = self._base_frame
        obj.id = self._obstacle_id

        if self._obstacle_mode == "add":
            obj.operation = CollisionObject.ADD
            box = SolidPrimitive()
            box.type = SolidPrimitive.BOX
            box.dimensions = [self._obstacle_size] * 3
            obj.primitives = [box]
            box_pose = Pose()
            box_pose.position = target_pose.position
            box_pose.orientation.w = 1.0
            obj.primitive_poses = [box_pose]
        else:
            obj.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [obj]

        request = ApplyPlanningScene.Request()
        request.scene = scene
        future = self._scene_client.call_async(request)
        self._executor.spin_until_future_complete(future, timeout_sec=self._scene_timeout)

        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"{SCENE_SERVICE_NAME} 调用异常: {exc}")
            return False

        if response is None or not response.success:
            self.get_logger().error(
                f"{SCENE_SERVICE_NAME} 未返回成功（{self._obstacle_mode}）"
            )
            return False

        if self._obstacle_mode == "add":
            self.get_logger().info(
                f"已添加障碍物 id={self._obstacle_id} "
                f"边长 {self._obstacle_size:.3f} m，中心在目标位姿点"
            )
        else:
            self.get_logger().info(f"已移除障碍物 id={self._obstacle_id}")
        return True

    def _lookup_tip_pose(self) -> Optional[Pose]:
        try:
            transform = self._tf_buffer.lookup_transform(
                self._base_frame, self._tip_link, Time()
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(
                f"TF 查询 {self._base_frame} -> {self._tip_link} 失败: {exc}"
            )
            return None

        pose = Pose()
        pose.position.x = transform.transform.translation.x
        pose.position.y = transform.transform.translation.y
        pose.position.z = transform.transform.translation.z
        pose.orientation = transform.transform.rotation
        return pose

    def _build_goal(self, target_pose: Pose) -> MoveGroup.Goal:
        request = MotionPlanRequest()
        request.group_name = self._group
        request.num_planning_attempts = self._attempts
        request.allowed_planning_time = self._planning_time
        request.max_velocity_scaling_factor = self._vel_scale
        request.max_acceleration_scaling_factor = self._acc_scale
        request.pipeline_id = self._pipeline_id
        request.planner_id = self._planner_id

        constraints = Constraints()

        position = PositionConstraint()
        position.header.frame_id = self._base_frame
        position.link_name = self._tip_link
        position.weight = 1.0
        region = BoundingVolume()
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        side = 2.0 * self._position_tolerance
        box.dimensions = [side, side, side]
        region.primitives = [box]
        box_pose = Pose()
        box_pose.position = target_pose.position
        box_pose.orientation.w = 1.0
        region.primitive_poses = [box_pose]
        position.constraint_region = region
        constraints.position_constraints = [position]

        orientation = OrientationConstraint()
        orientation.header.frame_id = self._base_frame
        orientation.link_name = self._tip_link
        orientation.orientation = target_pose.orientation
        orientation.absolute_x_axis_tolerance = self._orientation_tolerance
        orientation.absolute_y_axis_tolerance = self._orientation_tolerance
        orientation.absolute_z_axis_tolerance = self._orientation_tolerance
        orientation.weight = 1.0
        constraints.orientation_constraints = [orientation]

        request.goal_constraints = [constraints]

        options = PlanningOptions()
        options.plan_only = self._plan_only
        options.look_around = False
        options.replan = False

        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options = options
        return goal

    # -------------------------------------------------------------- 主流程

    def run(self) -> int:
        if self._target_joint not in JOINT_ORDER:
            self.get_logger().error(
                f"target_joint='{self._target_joint}' 不在受控六关节中：{JOINT_ORDER}"
            )
            return 2

        if self._obstacle_mode not in ("none", "add", "remove"):
            self.get_logger().error(
                f"obstacle='{self._obstacle_mode}' 非法，只允许 none/add/remove"
            )
            return 11

        if not self._wait_for_joint_state():
            self.get_logger().error("等待 /joint_states 超时")
            return 3

        current = [self._state[name] for name in JOINT_ORDER]
        target_joints = list(current)
        index = JOINT_ORDER.index(self._target_joint)
        target_joints[index] = current[index] + self._delta

        self.get_logger().info("当前六关节 (rad): " + format_vector(current))
        self.get_logger().info("求位姿用的目标关节 (rad): " + format_vector(target_joints))

        target_pose = self._call_fk(target_joints)
        if target_pose is None:
            return 5

        rpy = quat_to_rpy(target_pose.orientation)
        self.get_logger().info(
            f"目标位姿 {self._tip_link} in {self._base_frame}: "
            f"pos=({target_pose.position.x:+.4f}, {target_pose.position.y:+.4f}, "
            f"{target_pose.position.z:+.4f}) "
            f"rpy=({rpy[0]:+.4f}, {rpy[1]:+.4f}, {rpy[2]:+.4f})"
        )
        self.get_logger().info(
            f"位姿容差: 位置 ±{self._position_tolerance} m, "
            f"姿态 ±{self._orientation_tolerance} rad, "
            f"obstacle={self._obstacle_mode}, plan_only={self._plan_only}"
        )

        if not self._apply_obstacle(target_pose):
            return 10

        if not self._wait_for_server():
            self.get_logger().error(f"等待 Action Server {MOVE_ACTION_NAME} 超时")
            return 6

        goal = self._build_goal(target_pose)
        self.get_logger().info("发送 MoveGroup Goal（位姿目标）...")
        send_future = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
        self._executor.spin_until_future_complete(send_future)

        try:
            goal_handle = send_future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"发送 Goal 失败: {exc}")
            return 7

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("MoveGroup Goal 被拒绝")
            return 7

        self.get_logger().info("MoveGroup Goal 已接受，等待结果 ...")
        result_future = goal_handle.get_result_async()
        self._executor.spin_until_future_complete(result_future)

        try:
            wrapped = result_future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"获取结果失败: {exc}")
            return 8

        result = wrapped.result
        code = int(result.error_code.val)
        code_name = MOVEIT_ERROR_NAMES.get(code, f"UNKNOWN({code})")
        planned = result.planned_trajectory.joint_trajectory

        self.get_logger().info(f"error_code: {code} ({code_name})")
        if self._plan_only:
            self.get_logger().info(f"planning_time: {result.planning_time:.6f} s")
        else:
            self.get_logger().info(
                "planning_time: 该字段在执行分支不会被回填，"
                f"读到的是默认值 {result.planning_time:.6f} s"
            )
        self.get_logger().info(f"planned 轨迹点数: {len(planned.points)}")
        if planned.points:
            self.get_logger().info(
                f"planned 轨迹时长: {duration_sec(planned.points[-1].time_from_start):.6f} s"
            )

        if not self._plan_only and code == 1:
            self._spin_for(self._settle_sec)
            actual_pose = self._lookup_tip_pose()
            final_state = self._state
            if actual_pose is not None:
                rpy_actual = quat_to_rpy(actual_pose.orientation)
                pos_error = math.sqrt(
                    (actual_pose.position.x - target_pose.position.x) ** 2
                    + (actual_pose.position.y - target_pose.position.y) ** 2
                    + (actual_pose.position.z - target_pose.position.z) ** 2
                )
                ori_error = quat_angle_between(actual_pose.orientation, target_pose.orientation)
                self.get_logger().info(
                    f"执行后位姿 {self._tip_link} in {self._base_frame}: "
                    f"pos=({actual_pose.position.x:+.6f}, {actual_pose.position.y:+.6f}, "
                    f"{actual_pose.position.z:+.6f}) "
                    f"rpy=({rpy_actual[0]:+.6f}, {rpy_actual[1]:+.6f}, {rpy_actual[2]:+.6f})"
                )
                delta = [
                    actual_pose.position.x - target_pose.position.x,
                    actual_pose.position.y - target_pose.position.y,
                    actual_pose.position.z - target_pose.position.z,
                ]
                self.get_logger().info(
                    "位置误差逐轴 (m): dx={:+.6e} dy={:+.6e} dz={:+.6e} 欧氏={:.6e}".format(
                        delta[0], delta[1], delta[2], pos_error
                    )
                )
                exceeded = [
                    axis for axis, value in zip("xyz", delta)
                    if abs(value) > self._position_tolerance
                ]
                self.get_logger().info(
                    f"逐轴判定（阈值 ±{self._position_tolerance} m）: "
                    + ("三轴均未超差" if not exceeded else f"超差轴 {exceeded}")
                )
                self.get_logger().info(
                    f"姿态误差: {ori_error:.6e} rad ({math.degrees(ori_error):.3f} deg)"
                )
            else:
                self.get_logger().warn("未取到实际位姿，无法做位姿误差核对")
            if final_state is not None:
                self.get_logger().info(
                    "执行后六关节 (rad): "
                    + format_vector([final_state[name] for name in JOINT_ORDER])
                )

        if code == 1:
            self.get_logger().info("MoveGroup 报告 SUCCESS")
            return 0

        self.get_logger().error("MoveGroup 未返回 SUCCESS")
        return 9


def main(argv=None) -> int:
    argv = sys.argv if argv is None else argv
    rclpy.init(args=argv)
    node = PoseGoalClient()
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

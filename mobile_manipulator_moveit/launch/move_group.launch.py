import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command


def _load(path):
    with open(path, "r") as f:
        return yaml.safe_load(f)


def generate_launch_description():
    desc_share = get_package_share_directory("mobile_manipulator_description")
    mv_share = get_package_share_directory("mobile_manipulator_moveit")
    ur_share = get_package_share_directory("ur_moveit_config")

    urdf = os.path.join(desc_share, "urdf", "mobile_manipulator.urdf.xacro")
    srdf = os.path.join(mv_share, "srdf", "mobile_manipulator.srdf")
    if not os.path.exists(srdf):
        raise RuntimeError(
            "SRDF 不存在：%s\n先按 tools/gen_srdf.py 的说明生成它（它是从展开后的 URDF 自动生成的，"
            "不能手写：20 多个 link 的 disable_collisions 手写必漏）。" % srdf)
    with open(srdf, "r") as f:
        srdf_text = f.read()

    # ---- 复用 stock ur_moveit_config 的两份 yaml：它们的结构是这套机器上跑通过的
    kin_raw = _load(os.path.join(ur_share, "config", "kinematics.yaml"))
    kin = kin_raw.get("/**", {}).get("ros__parameters", {}).get(
        "robot_description_kinematics", kin_raw)

    jl_raw = _load(os.path.join(ur_share, "config", "joint_limits.yaml"))
    jl = jl_raw.get("/**", {}).get("ros__parameters", jl_raw)

    # ompl_planning.yaml 里只有 planner_configs（插件与 adapters 由这里补）
    ompl = dict(_load(os.path.join(ur_share, "config", "ompl_planning.yaml")))
    ompl["planning_plugins"] = ["ompl_interface/OMPLPlanner"]
    # 注意两件事，都是实测换来的：
    # 1) 本机 planning_pipeline.cpp 把 request_adapters 读成**一个字符串**（不是列表）：
    #    传列表直接崩 "expected [string] got [string_array]"。而 planning_plugins 接受列表。
    #    两者类型不同，是 Humble 中期改过一次的痕迹，不要"统一成列表"。
    # 2) 下面 6 个适配器名是这台机器自己打印的清单里的（2026-12-08 首次启动时
    #    "Declared types are ..." 那行）。Rolling 的 CheckStartStateBounds /
    #    CheckStartStateCollision / ValidateWorkspaceBounds 在这里**不存在**，
    #    写错名字不会崩，只会插不进链路（plan 少做边界检查）。
    ompl["request_adapters"] = " ".join([
        "default_planner_request_adapters/AddTimeOptimalParameterization",
        "default_planner_request_adapters/ResolveConstraintFrames",
        "default_planner_request_adapters/FixWorkspaceBounds",
        "default_planner_request_adapters/FixStartStateBounds",
        "default_planner_request_adapters/FixStartStateCollision",
        "default_planner_request_adapters/FixStartStatePathConstraints",
    ])
    # stock 的 yaml 里不一定有我们这一组的条目；缺了就补一个最小可用的
    if "ur_manipulator" not in ompl:
        pc = ompl.get("planner_configs") or {}
        prefer = [k for k in pc if "RRTConnect" in k] or list(pc)[:1]
        ompl["ur_manipulator"] = {
            "planner_configs": prefer,
            "projection_evaluator": "joints(shoulder_pan_joint,shoulder_lift_joint)",
        }

    ctrl = _load(os.path.join(mv_share, "config", "moveit_controllers.yaml"))

    params = {
        # 描述：与 robot_state_publisher 用的是同一个 xacro，必须一致，否则状态与模型会对不上
        "robot_description": ParameterValue(Command(["xacro ", urdf]), value_type=str),
        "robot_description_semantic": srdf_text,
        "robot_description_kinematics": kin,
        "robot_description_planning": jl,
        # Humble 的写法：planning_pipelines 是列表，每个 pipeline 的参数在自己的命名空间下
        "planning_pipelines": ["ompl"],
        "ompl": ompl,
        "default_planning_pipeline": "ompl",
        "use_sim_time": True,
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        "moveit_controller_manager":
            "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": ctrl["moveit_simple_controller_manager"],
        "trajectory_execution": {
            "allowed_execution_duration_scaling": 1.2,
            "allowed_goal_duration_margin": 0.5,
            "allowed_start_tolerance": 0.01,
        },
    }

    return LaunchDescription([
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[params],
        ),
    ])

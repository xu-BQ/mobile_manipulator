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
    def _strip_ros(raw):
        """只剥 / ** / ros__parameters 这一层（ROS2 的 yaml 包装）。"""
        if isinstance(raw, dict) and "/**" in raw:
            raw = raw["/**"].get("ros__parameters", raw)
        return raw

    # 运动学：最终要 {"ur_manipulator": {...}}
    kin_raw = _load(os.path.join(ur_share, "config", "kinematics.yaml"))
    kin = _strip_ros(kin_raw)
    if isinstance(kin, dict) and "robot_description_kinematics" in kin:
        kin = kin["robot_description_kinematics"]

    # 关节限位：最终要 {"joint_limits": {关节名: {...}}}
    # 注意这里**必须保留 joint_limits 这一层** —— 它就是 MoveIt 读的
    # robot_description_planning.joint_limits.<关节>。剥掉它等于没有限位。
    jl_raw = _load(os.path.join(ur_share, "config", "joint_limits.yaml"))
    jl = _strip_ros(jl_raw)
    if isinstance(jl, dict) and "robot_description_planning" in jl:
        jl = jl["robot_description_planning"]
    if not (isinstance(jl, dict) and isinstance(jl.get("joint_limits"), dict)):
        jl = {"joint_limits": jl}     # 兜底：文件是裸的 {关节名: {...}}

    # ompl_planning.yaml 里只有 planner_configs（插件与 adapters 由这里补）
    ompl = dict(_load(os.path.join(ur_share, "config", "ompl_planning.yaml")))
    ompl["planning_plugins"] = ["ompl_interface/OMPLPlanner"]
    # 同一份配置里，复数与单数都写：实测它读的是 ompl.* 命名空间下的参数
    # （崩溃信息 parameter 'ompl.request_adapters' 已证明），而只写复数时
    # 跑起来的仍是 chomp（19:01 与 19:03 两次日志里的 chomp_planner 都在）。
    ompl["planning_plugin"] = "ompl_interface/OMPLPlanner"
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

    # 诊断输出：启动时把解析出来的结构打到 launch 的 stdout（/tmp/moveit.log 里能看到）
    print("[moveit-launch] kinematics 组：%s" % list(kin))
    print("[moveit-launch] joint_limits 顶层键：%s" % (list(jl) if isinstance(jl, dict) else type(jl)))
    if isinstance(jl, dict) and isinstance(jl.get("joint_limits"), dict):
        print("[moveit-launch] joint_limits 里 %d 个关节：%s"
              % (len(jl["joint_limits"]), list(jl["joint_limits"])[:8]))
    else:
        print("[moveit-launch] 警告：joint_limits 结构不对，TOTG 会因为没有限位而返回 -2")
    print("[moveit-launch] ompl 顶层键：%s" % list(ompl))
    print("[moveit-launch] ompl planner_configs 共 %d 个，前 6 个：%s"
          % (len(ompl.get("planner_configs") or {}), list(ompl.get("planner_configs") or {})[:6]))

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
        # 根命名空间也写一份：实测这台机器上 move_group 用的是"根参数那一个"规划管线，
        # 只写 ompl.* 会落到默认的 chomp（CHOMP 只吃关节空间目标，笛卡尔目标直接 -16；
        # 关节目标它也会优化 200 次后自己判 "Motion plan is invalid" → -2）。
        #
        # 关键：单数 planning_plugin 也要写。两次实测（2026-12-08 18:47 / 18:56）证明
        # default_planning_pipeline=ompl、planning_pipelines=['ompl']、节点上没有任何
        # chomp 参数，跑起来的仍然是 chomp —— 它读的是单数这一份。
        "planning_plugin": "ompl_interface/OMPLPlanner",
        "planning_plugins": ["ompl_interface/OMPLPlanner"],
        "request_adapters": ompl["request_adapters"],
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

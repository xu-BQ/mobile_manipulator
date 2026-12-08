#!/usr/bin/env python3
"""发一个真实的 MoveGroup 目标：规划 + 执行，并回答三个问题。

为什么不是"发个目标看它动没动"：
  1. 规划点数 vs 执行点数 —— 执行器是 joint_trajectory_controller，它可能拒绝、
     截断或超时；只看到"动了"不能说明轨迹被完整跟踪。
  2. 底盘会不会被推走 —— 40 kg 底盘在 4 个轮子上，零速指令不锁位置，臂的
     反作用力矩可能让整车漂。必须在同一段时间里量 odom->base_link 的前后差。
  3. 就近解问题 —— 上一个探针的 IK 解里 shoulder_lift=-5.7799（与当前差 241°）。
     规划器是照抄这个解（绕大圈），还是自己就近化（119°）？从规划轨迹的首末
     点逐关节算差值就能答，不需要猜。

判定口径：
  * 规划 error_code == 1 且规划点数 > 0；
  * 执行分支：执行点数 > 0，且 tool0 实到位姿与目标位置差 < 5 mm；
  * 底盘漂移只报告、不判定 —— 它是"现象"，不是"失败"。

用法：
  python3 tools/arm_move_test.py --plan-only      # 只规划，不动
  python3 tools/arm_move_test.py                 # 规划 + 执行
  python3 tools/arm_move_test.py --pose 0.45,0.00,0.40 --rpy 180,0,0
"""
import argparse
import importlib
import math
import random
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration as MsgDuration
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, JointConstraint,
                            MotionPlanRequest, OrientationConstraint,
                            PlanningOptions, PositionConstraint, RobotState)
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
import tf2_ros

ARM_JOINTS = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
]


def fields(obj):
    return obj.get_fields_and_field_types()


def rpy_to_quat(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def quat_angle(q1, q2):
    dot = abs(sum(a * b for a, b in zip(q1, q2)))
    dot = max(-1.0, min(1.0, dot))
    return math.degrees(2.0 * math.acos(dot))


def wrap_deg(d):
    """把角度差归一到 (-180, 180]，用来判断"绕大圈"。"""
    while d > 180.0:
        d -= 360.0
    while d <= -180.0:
        d += 360.0
    return d


def dump(obj):
    return ", ".join("%s:%s" % (k, v) for k, v in fields(obj).items())


def setf(obj, name, val):
    f = fields(obj)
    if name not in f:
        raise SystemExit("字段 %s 不存在；%s 可用字段：%s"
                         % (name, type(obj).__name__, dump(obj)))
    setattr(obj, name, val)


def getf(obj, name, default=None):
    return getattr(obj, name) if name in fields(obj) else default


def pick_nested(obj, suffix="IKRequest"):
    for k, t in fields(obj).items():
        if t.split("/")[-1] == suffix:
            return k
    for k, t in fields(obj).items():
        if "IKRequest" in t:
            return k
    raise SystemExit("%s 里找不到嵌的 IK 请求字段；可用字段：%s"
                     % (type(obj).__name__, dump(obj)))


# 全量关节快照（含轮子/手指），诊断时拿它拼非 diff 的 RobotState
_FULL = {"names": [], "pos": []}


def load_srv(type_str):
    parts = type_str.split("/")
    if len(parts) != 3:
        raise SystemExit("服务类型串看不懂：%s" % type_str)
    mod = importlib.import_module("%s.%s" % (parts[0], parts[1]))
    return getattr(mod, parts[2])


def wait_service(node, prefer, contains, timeout=20.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        for name, types in node.get_service_names_and_types():
            if name == prefer and types:
                return name, types[0]
        for name, types in node.get_service_names_and_types():
            for t in types:
                if any(c in t for c in contains):
                    return name, t
        rclpy.spin_once(node, timeout_sec=0.2)
    return None, None


def solve_ik(node, args, pos, quat, state):
    """笛卡尔 -> 关节：带避碰的 IK，失败就换种子重试。

    为什么必须重试：KDL 每个请求只返回**一个**解，那个解撞上底盘就报 -31，
    它不会自己换分支。实测同一个位姿，从 home 出发 -31，从别的构型出发却是 1。
    所以真正决定成败的是种子。"""
    ik_name, ik_type = wait_service(node, "/compute_ik",
                                    ["GetPositionIK", "ComputeIK"])
    if ik_name is None:
        print("【失败】图里没有 IK 服务")
        return None
    ik_cls = load_srv(ik_type)
    ps = PoseStamped()
    ps.header.frame_id = args.frame
    ps.header.stamp = node.get_clock().now().to_msg()
    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = pos
    ps.pose.orientation.x, ps.pose.orientation.y = quat[0], quat[1]
    ps.pose.orientation.z, ps.pose.orientation.w = quat[2], quat[3]
    base = [state[j] for j in ARM_JOINTS]
    cli = node.create_client(ik_cls, ik_name)

    def _try(seed, avoid):
        """一次 IK 请求。返回 (error_code, 解 或 None)。"""
        js = JointState()
        js.name = list(ARM_JOINTS)
        js.position = list(seed)
        req = ik_cls.Request()
        ikr = getattr(req, pick_nested(req))
        setf(ikr, "group_name", args.group)
        setf(ikr, "ik_link_name", args.link)
        setf(ikr, "pose_stamped", ps)
        if "avoid_collisions" in fields(ikr):
            ikr.avoid_collisions = bool(avoid)
        if "robot_state" in fields(ikr):
            rs = ikr.robot_state
            rs.joint_state = js
            rs.is_diff = False
            ikr.robot_state = rs
        tft = fields(ikr).get("timeout")
        if tft in ("float64", "double", "float32"):
            ikr.timeout = 0.5
        elif tft is not None:
            ikr.timeout = MsgDuration(sec=0, nanosec=500000000)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=20.0)
        if fut.result() is None:
            return None, None
        res = fut.result()
        ec = getf(res, "error_code")
        code = ec.val if ec is not None else None
        if code != 1:
            return code, None
        sol = res.solution.joint_state
        d = dict(zip(sol.name, sol.position))
        if any(j not in d for j in ARM_JOINTS):
            return code, None
        return code, [d[j] for j in ARM_JOINTS]

    tries = max(1, int(args.ik_tries))
    avoid = not args.ik_ignore_collision
    for k in range(tries):
        if k == 0:
            seed = list(base)
        else:
            rng = random.Random(k * 7919)          # 固定种子：结果可复现
            seed = [base[i] + rng.uniform(-0.5, 0.5)
                    for i in range(len(ARM_JOINTS))]
        code, sol = _try(seed, avoid)
        if sol is None:
            print("  第 %d 次：error_code=%s，换种子再试" % (k + 1, code))
            continue
        if k > 0:
            print("  第 %d 次换种子才拿到解" % (k + 1))
        return sol

    # 诊断：六次都失败时忽略碰撞再解一次，用来分辨"被物体挡住"和"够不到"
    code_ign, sol_ign = _try(base, False)
    if sol_ign is not None:
        print("【诊断】%d 个种子都拿不到无碰撞解，但忽略碰撞后 error_code=1" % tries)
        print("        → 这个位姿**够得到**，是规划场景里的物体把它占住了")
        print("        忽略碰撞的解：--joints \"%s\""
              % ",".join("%.4f" % v for v in sol_ign))
        print("        下面直接查它撞了谁（不用你复制任何数字）：")
        diag_contacts(node, sol_ign)
    else:
        print("【失败】换了 %d 个种子都没拿到无碰撞解；忽略碰撞也失败（code=%s）"
              % (tries, code_ign))
        print("        → 该位姿在这个安装高度下确实到不了")
    return None



def diag_contacts(node, vals, wait=6.0):
    """把"忽略碰撞的解"直接喂给 /check_state_validity，让 MoveIt 报撞了谁。

    为什么写在工具里而不是让用户复制：上一步把人肉复制的关节值抄错了一次，
    这种环节不该由人做。这里全程自动，且**套不了 ACM**——所以永远会看到
    base_link_inertia↔base_chassis 这类焊接面，只看"除已知噪声外多出来的那一对"。
    """
    if not _FULL["names"] or len(_FULL["pos"]) != len(_FULL["names"]):
        print("        （拿不到全量 /joint_states，跳过接触检查）")
        return
    try:
        cls = load_srv("moveit_msgs/srv/GetStateValidity")
    except Exception as exc:
        print("        （GetStateValidity 载入失败：%s）" % exc)
        return
    cli = None
    for name in ("/check_state_validity", "/move_group/check_state_validity"):
        cand = node.create_client(cls, name)
        if cand.wait_for_service(timeout_sec=wait):
            cli = cand
            break
    if cli is None:
        print("        （/check_state_validity 不可用，跳过接触检查）")
        return

    d = dict(zip(_FULL["names"], _FULL["pos"]))
    for j, v in zip(ARM_JOINTS, vals):
        d[j] = float(v)
    names = list(d.keys())
    pos = [d[n] for n in names]

    req = cls.Request()
    req.robot_state.joint_state.name = list(names)
    req.robot_state.joint_state.position = list(pos)
    req.robot_state.is_diff = False
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
    res = fut.result()
    if res is None:
        print("        （接触检查无返回）")
        return

    noise = {("base_link_inertia", "base_chassis"), ("base_chassis", "base_link_inertia"),
             ("flange", "gripper_base"), ("gripper_base", "flange"),
             ("wrist_3_link", "gripper_base"), ("gripper_base", "wrist_3_link")}
    hit = []
    for c in (getattr(res, "contacts", []) or []):
        a, b = str(getattr(c, "contact_body_1", "?")), str(getattr(c, "contact_body_2", "?"))
        if (a, b) in noise:
            continue
        hit.append((a, b, c.position.x, c.position.y, c.position.z))
    print("        该解的 raw 接触 %d 处；除去焊接面上的已知噪声，多出 %d 处"
          % (len(getattr(res, "contacts", []) or []), len(hit)))
    for a, b, x, y, z in hit:
        print("          %-22s ↔ %-18s 位置 (%.3f, %.3f, %.3f)" % (a, b, x, y, z))
    if hit:
        print("        → 上面这一对就是 IK 六种子全 -31 的真凶")
    else:
        print("        → 没有额外接触，那问题不在几何，而在 SRDF/ACM 之外的别处")


def cart_move(node, args, tool_pose, dz, label="下降", dx=0.0, dy=0.0):
    """沿世界 z 走一段直线（dz>0 上抬、dz<0 下降），算完不执行。

    为什么抓取/搬运必须用直线而不是 OMPL：OMPL 给你一条随机绕行的轨迹，
    末端会在垂直方向上晃，夹住箱子的那一瞬间就被带偏了；直线段才能保证
    指尖是"贴着箱面垂直下去 / 垂直提起来"。

    返回 (fraction, 点数, RobotTrajectory 或 None)。执行交给 exec_traj。"""
    svc_name, svc_type = wait_service(node, "/compute_cartesian_path", ["Cartesian"])
    if svc_name is None:
        print("【失败】图里没有 /compute_cartesian_path")
        return None, 0
    cls = load_srv(svc_type)
    req = cls.Request()
    if "header" in fields(req):
        req.header.frame_id = args.frame
        req.header.stamp = node.get_clock().now().to_msg()
    if "group_name" in fields(req):
        setf(req, "group_name", args.group)
    if "start_state" in fields(req):
        rs = getattr(req, "start_state")
        rs.is_diff = False          # 空 + is_diff=False = 用当前状态
        setattr(req, "start_state", rs)
    wp = Pose()
    wp.position.x, wp.position.y = tool_pose[0] + dx, tool_pose[1] + dy
    wp.position.z = tool_pose[2] + dz
    wp.orientation.x, wp.orientation.y = tool_pose[3], tool_pose[4]
    wp.orientation.z, wp.orientation.w = tool_pose[5], tool_pose[6]
    setf(req, "waypoints", [wp])
    for k, v in (("max_step", args.cart_step), ("jump_threshold", 0.0),
                 ("avoid_collisions", True),
                 ("max_velocity_scaling_factor", args.vel),
                 ("max_acceleration_scaling_factor", args.acc)):
        if k in fields(req):
            setf(req, k, v)

    cli = node.create_client(cls, svc_name)
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=40.0)
    if fut.result() is None:
        print("【失败】%s 调用无返回" % svc_name)
        return None, 0
    res = fut.result()
    frac = getf(res, "fraction")
    ec = getf(res, "error_code")
    sol = getf(res, "solution")
    pts = 0
    if sol is not None and hasattr(sol, "joint_trajectory"):
        pts = len(sol.joint_trajectory.points)
    code = ec.val if ec is not None else None
    print("\n直线%s dz=%+.3f dx=%+.3f dy=%+.3f m（步长 %.3f m，避碰开）："
          "fraction=%.3f，%d 点，error_code=%s"
          % (label, dz, dx, dy, args.cart_step,
             frac if frac is not None else -1.0, pts, code))
    print("  目标终点 t=(%.4f, %.4f, %.4f)" % (wp.position.x, wp.position.y, wp.position.z))
    if frac is not None and frac < 0.999:
        print("  fraction<1 说明有段走不通（多半是碰撞或超限位），抓取前必须先解决")
    traj = getf(res, "solution")
    return frac, pts, traj


def exec_traj(node, traj, label, timeout=60.0):
    """把一条 RobotTrajectory 交给 move_group 的 /execute_trajectory 执行。

    为什么用这个动作而不是自己拼 FollowJointTrajectory：
    MoveIt 会替你做控制器分发、时间参数化、路径容差，并且把执行结果按
    MoveItErrorCodes 回给我们 —— 用它，直线段和 OMPL 段就是同一条执行链。
    """
    if traj is None:
        print("【失败】%s 没有可执行轨迹" % label)
        return False
    cli = ActionClient(node, ExecuteTrajectory, "/execute_trajectory")
    if not cli.wait_for_server(timeout_sec=10.0):
        print("【失败】图里没有 /execute_trajectory")
        return False
    goal = ExecuteTrajectory.Goal()
    goal.trajectory = traj
    send = cli.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send, timeout_sec=10.0)
    gh = send.result()
    if gh is None or not gh.accepted:
        print("【失败】%s 轨迹被拒绝（目标状态或控制器不可用）" % label)
        return False
    resf = gh.get_result_async()
    rclpy.spin_until_future_complete(node, resf, timeout_sec=timeout)
    res = resf.result()
    if res is None:
        print("【失败】%s 执行无返回（超时 %.0f s）" % (label, timeout))
        return False
    code = getf(res.result, "error_code")
    code = code.val if hasattr(code, "val") else code
    print("%s执行：error_code=%s" % (label, code))
    return code == 1


def fk_check(node, args, vals):
    """用 /compute_fk 算一组关节对应的 tool0 位置。只用来做自检。"""
    fk_name, fk_type = wait_service(node, "/compute_fk",
                                    ["GetPositionFK", "ComputeFK"])
    if fk_name is None:
        return None
    cls = load_srv(fk_type)
    req = cls.Request()
    if "header" in fields(req):
        req.header.frame_id = args.frame
        req.header.stamp = node.get_clock().now().to_msg()
    setf(req, "fk_link_names", [args.link])
    rs = RobotState()
    rs.joint_state.name = list(ARM_JOINTS)
    rs.joint_state.position = list(vals)
    rs.is_diff = False
    setf(req, "robot_state", rs)
    cli = node.create_client(cls, fk_name)
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    res = fut.result()
    if res is None:
        return None
    poses = getf(res, "pose_stamped")
    if not poses:
        return None
    p = poses[0].pose
    return (p.position.x, p.position.y, p.position.z)


LIST_ARGS = ("--joints", "--pose", "--rpy", "--vel", "--acc")


def fix_dash_lists(argv):
    """把 "--joints -2.87,..." 改写成 "--joints=-2.87,..."。

    argparse 的负数识别只认纯数字（-5 / -1.5），" -2.87,-2.24,..." 这种
    以负号开头的列表会被当成另一个选项，直接报 "expected one argument"。
    实测踩过两次：关节目标全是负值时必犯。"""
    runtime_skip = {"--vel", "--acc"}
    out, i = [], 0
    while i < len(argv):
        a = argv[i]
        if a in LIST_ARGS and i + 1 < len(argv):
            nxt = argv[i + 1]
            if a not in runtime_skip and nxt.startswith("-") and "," in nxt:
                out.append(a + "=" + nxt)
                i += 2
                continue
        out.append(a)
        i += 1
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--group", default="ur_manipulator")
    ap.add_argument("--link", default="tool0")
    ap.add_argument("--frame", default="odom")
    ap.add_argument("--base-link", default="base_link", help="用来量底盘漂移的 link")
    ap.add_argument("--pose", default="0.45,0.00,0.40")
    ap.add_argument("--rpy", default="180,0,0")
    ap.add_argument("--tol-pos", type=float, default=0.01, help="位置约束球半径（米）")
    ap.add_argument("--tol-ang", type=float, default=0.05, help="姿态容差（弧度）")
    ap.add_argument("--plan-time", type=float, default=10.0)
    ap.add_argument("--wait", type=float, default=180.0,
                    help="等多久（秒）。仿真比实时慢时执行会拖长，默认给 180")
    ap.add_argument("--vel", type=float, default=0.3, help="速度缩放")
    ap.add_argument("--acc", type=float, default=0.3, help="加速度缩放")
    ap.add_argument("--joints", default="",
                    help="关节目标：6 个值逗号分隔（顺序为 shoulder_pan, shoulder_lift, "
                         "elbow, wrist_1, wrist_2, wrist_3）。给了就走关节约束，不走笛卡尔约束")
    ap.add_argument("--j-tol", type=float, default=0.005, help="关节目标容差（弧度）")
    ap.add_argument("--no-start", action="store_true",
                    help="不显式填 start_state（回到\"留空让服务端用当前状态\"的做法）")
    ap.add_argument("--no-diff", action="store_true",
                    help="不设 planning_scene_diff（默认会设 is_diff=true 的空 diff）")
    ap.add_argument("--pipeline", default="",
                    help="若 MotionPlanRequest 有 pipeline_id 字段，就在这里指定管线名（如 ompl）")
    ap.add_argument("--no-unwrap", action="store_true",
                    help="不把 IK 解折到离当前构型最近的等价角（默认折）")
    ap.add_argument("--no-fk-check", action="store_true",
                    help="跳过折角前后的 FK 自检")
    ap.add_argument("--from-topic", nargs="?", const="/perception/target_pose",
                    default="",
                    help="从该话题读 PoseStamped 当目标；不带值时默认 /perception/target_pose")
    ap.add_argument("--above", type=float, default=0.17,
                    help="预抓取高度 = 物体中心 + 该值（默认 0.17 对应 0.10 高箱子的顶+0.12）")
    ap.add_argument("--obj-depth", type=float, default=0.06,
                    help="物体沿视线方向的厚度（米）。检测只看得见一个面，箱心要往里推一半")
    ap.add_argument("--cam-link", default="camera_link",
                    help="判定视线方向用的相机 link")
    ap.add_argument("--wait-topic", type=float, default=5.0,
                    help="等话题消息的秒数")
    ap.add_argument("--ik-ignore-collision", action="store_true",
                    help="IK 时不做碰撞检查（要刻意进到物体里时用）")
    ap.add_argument("--ik-tries", type=int, default=6,
                    help="IK 换种子重试次数（KDL 每次只给一个解，撞了就 -31）")
    ap.add_argument("--ik", action="store_true",
                    help="把 --pose 的目标先用带避碰的 IK 解成关节目标再规划（绕开笛卡尔约束采样）")
    ap.add_argument("--plan-only", action="store_true", help="只规划，不执行")
    ap.add_argument("--frames", action="store_true", help="只打印 TF 里的 frame 后退出")
    ap.add_argument("--cart-drop", type=float, default=0.0,
                    help="到位后再算一条向下的直线路径（米）；加 --cart-exec 才会执行")
    ap.add_argument("--cart-to", type=float, default=None,
                    help="直线段终点的世界 z（绝对，米）。比 --cart-drop 的相对量稳，"
                         "执行误差不会累加到下一段")
    ap.add_argument("--cart-dx", type=float, default=0.0, help="直线段的 x 位移（米）")
    ap.add_argument("--cart-dy", type=float, default=0.0, help="直线段的 y 位移（米）")
    ap.add_argument("--cart-lift", type=float, default=0.0,
                    help="沿 +z 上抬（米），配合 --cart-only 用")
    ap.add_argument("--cart-exec", action="store_true",
                    help="把算出来的直线段真正执行（走 /execute_trajectory）")
    ap.add_argument("--cart-only", action="store_true",
                    help="只做直线搬运：不算 IK、不规划，从当前末端位姿走 --cart-lift/--cart-drop")
    ap.add_argument("--cart-step", type=float, default=0.01, help="直线路径离散步长（米）")
    ap.add_argument("--settle", type=float, default=2.0, help="执行后静置秒数再测位姿")
    ap.add_argument("--tol-goal", type=float, default=0.005, help="到位判定（米）")
    args = ap.parse_args(fix_dash_lists(sys.argv[1:]))
    pos = [float(v) for v in args.pose.split(",")]
    rpy = [math.radians(float(v)) for v in args.rpy.split(",")]

    rclpy.init()
    node = Node("arm_move_test")
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)

    # 先空转 3 s：/tf_static（固定关节）与 /tf（活动关节）都是异步到达的，
    # 上一版就是在这里翻车 —— 收到 /joint_states 后立刻查 TF，frame 还没进缓冲。
    t0 = time.time()
    while time.time() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    # ---- 当前关节状态
    state = {}

    full = {"names": [], "pos": []}

    def on_js(msg):
        for n, p in zip(msg.name, msg.position):
            if n in ARM_JOINTS:
                state[n] = p
        if not full["names"]:            # 第一条消息就存全量（含轮子等非臂关节）
            full["names"] = list(msg.name)
            full["pos"] = list(msg.position)
        else:                            # 之后保持最新，诊断要用当前手指位置
            cur = dict(zip(msg.name, msg.position))
            _FULL["names"] = list(msg.name)
            _FULL["pos"] = [float(cur[n]) for n in msg.name]

    node.create_subscription(JointState, "/joint_states", on_js, 10)
    if args.frames:
        print("TF 缓冲里的 frame：")
        for line in buf.all_frames_as_yaml().splitlines():
            print("  " + line)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(0)

    t0 = time.time()
    while len(state) < len(ARM_JOINTS) and time.time() - t0 < 10.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if len(state) < len(ARM_JOINTS):
        print("【失败】/joint_states 凑不齐 6 个臂关节（只有 %d 个）" % len(state))
        node.destroy_node(); rclpy.shutdown(); sys.exit(2)
    print("执行前臂关节：" + ", ".join("%s=%.3f" % (j, state[j]) for j in ARM_JOINTS))

    def dump_frames():
        print("TF 缓冲里的 frame：")
        for line in buf.all_frames_as_yaml().splitlines():
            print("  " + line)

    def look(parent, child, wait=10.0):
        """TF 是异步到达的（/tf_static 瞬时、/tf 动态），不能假设"一启动就有"。
        等不到就把缓冲里的 frame 打出来，直接看到缺哪一段。"""
        t0 = time.time()
        while time.time() - t0 < wait:
            if buf.can_transform(parent, child, Time()):
                break
            rclpy.spin_once(node, timeout_sec=0.1)
        if not buf.can_transform(parent, child, Time()):
            print("【失败】TF 里没有 %s -> %s（等了 %.0f s）" % (parent, child, wait))
            dump_frames()
            return None
        try:
            tf = buf.lookup_transform(parent, child, Time())
        except Exception as e:            # noqa: BLE001 —— 这里就是要抓住一切失败原因
            print("【失败】查不到 TF %s -> %s：%s" % (parent, child, e))
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        return (t.x, t.y, t.z, q.x, q.y, q.z, q.w)

    base_before = look(args.frame, args.base_link, wait=8.0)
    if base_before is None:
        base_before = look(args.frame, "base_footprint", wait=3.0)
        if base_before is None:
            print("【失败】连底盘都不在 TF 里，量不了漂移。先跑 --frames 看缓冲里有什么。")
            node.destroy_node(); rclpy.shutdown(); sys.exit(2)
        print("注意：base_link 不在 TF 里，漂移改用 base_footprint 量（两者固定连接，等价）")
    tool_before = look(args.frame, args.link, wait=6.0)
    print("执行前 %s：t=(%.4f, %.4f, %.4f)" % (args.base_link, *base_before[:3]))
    if tool_before is None:
        print("注意：%s 不在 TF 里，末端到位判定改用关节空间代理指标。" % args.link)
    else:
        print("执行前 %s：t=(%.4f, %.4f, %.4f)" % (args.link, *tool_before[:3]))

    # ---- --cart-only：不算 IK、不规划，只从当前末端位姿走一条直线 ----
    # 用途：抓住之后竖直提起来。提的时候不能让 MoveIt 重新规划，否则末端会晃。
    if args.cart_only:
        if args.cart_to is not None:
            dz = args.cart_to - (tool_before[2] if tool_before is not None else 0.0)
        else:
            dz = args.cart_lift if args.cart_lift > 0.0 else -args.cart_drop
        if abs(dz) < 1e-6 and abs(args.cart_dx) < 1e-6 and abs(args.cart_dy) < 1e-6:
            print("【失败】--cart-only 需要 --cart-lift / --cart-drop / --cart-dx / --cart-dy")
            node.destroy_node(); rclpy.shutdown(); sys.exit(2)
        if tool_before is None:
            print("【失败】末端 TF 不可用，量不到起点")
            node.destroy_node(); rclpy.shutdown(); sys.exit(2)
        label = "平移" if (abs(dz) < 1e-6 and (abs(args.cart_dx) > 1e-6 or abs(args.cart_dy) > 1e-6)) \
            else ("上升" if dz > 0 else "下降")
        print("\n直线搬运：起点 %s t=(%.4f, %.4f, %.4f)，%s %.3f m"
              % (args.link, tool_before[0], tool_before[1], tool_before[2], label, abs(dz)))
        cart = cart_move(node, args, tool_before, dz, label,
                         dx=args.cart_dx, dy=args.cart_dy)
        if cart[0] is None or cart[0] < 0.999:
            print("【失败】直线只走了 %.3f，拒绝执行半截轨迹"
                  % (cart[0] if cart[0] is not None else -1.0))
            node.destroy_node(); rclpy.shutdown(); sys.exit(4)
        if not args.cart_exec:
            print("（只算了没走；加 --cart-exec 才会真的动）")
            node.destroy_node(); rclpy.shutdown(); sys.exit(0)
        if not exec_traj(node, cart[2], "直线" + label):
            node.destroy_node(); rclpy.shutdown(); sys.exit(4)
        t2 = look(args.frame, args.link, wait=8.0)
        if t2 is None:
            print("【失败】执行后查不到末端位姿")
            node.destroy_node(); rclpy.shutdown(); sys.exit(4)
        d3 = math.dist(t2[:3], tool_before[:3])
        want3 = math.sqrt(dz * dz + args.cart_dx ** 2 + args.cart_dy ** 2)
        print("\n执行后 %s：t=(%.4f, %.4f, %.4f)" % (args.link, t2[0], t2[1], t2[2]))
        got = t2[2] - tool_before[2]
        print("实际竖直位移 %+.4f m（目标 %+.4f m，差 %.4f m）"
              % (got, dz, abs(got - dz)))
        print("实际三维位移 %.4f m（目标 %.4f m）" % (d3, want3))
        ok = abs(got - dz) <= 0.01 and d3 <= want3 + 0.01
        print("判定：直线%s %s" % (label, "通过" if ok else "未通过（超过 1 cm）"))
        node.destroy_node(); rclpy.shutdown(); sys.exit(0 if ok else 4)

    # ---- 可选：直接从检测话题取目标位姿（省掉人肉抄数）
    if args.from_topic:
        got = []
        node.create_subscription(PoseStamped, args.from_topic, got.append, 10)
        print("\n等 %s 上的 PoseStamped，最多 %.0f s …" % (args.from_topic, args.wait_topic))
        t0 = time.time()
        while time.time() - t0 < args.wait_topic and len(got) < 20:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not got:
            print("【失败】%s 上没收到消息。检测节点在跑吗？（ros2 topic hz %s 可验证）"
                  % (args.from_topic, args.from_topic))
            node.destroy_node(); rclpy.shutdown(); sys.exit(2)
        fr = got[-1].header.frame_id
        if fr and fr != args.frame:
            print("【警告】检测给的是 %s 系，本工具按 %s 系算（无导航位移时两者重合）"
                  % (fr, args.frame))
        xs = [m.pose.position.x for m in got]
        ys = [m.pose.position.y for m in got]
        zs = [m.pose.position.z for m in got]
        print("收到 %d 条，抖动 x=%.4f y=%.4f z=%.4f m"
              % (len(got), max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)))
        m = got[-1]
        bx, by, bz = m.pose.position.x, m.pose.position.y, m.pose.position.z

        # 检测给的是"可见面"中心：尺寸里宽那一维≈0 就说明只看到一个平面。
        # 箱心要沿视线方向往里推半个厚度，否则抓取点会落在近侧面上。
        # 实测：箱子实际在 x=0.45，检测给 0.42，差 0.03 正好是 0.06 的一半。
        if args.obj_depth > 0 and args.cam_link:
            cam = look(args.frame, args.cam_link, wait=3.0)
            if cam is None:
                print("【警告】%s 不在 TF 里，跳过面→心补偿（抓取点会偏在近侧面上）"
                      % args.cam_link)
            else:
                dx, dy = bx - cam[0], by - cam[1]
                n = math.hypot(dx, dy)
                if n > 1e-6:
                    half = args.obj_depth / 2.0
                    bx += half * dx / n
                    by += half * dy / n
                    print("面→心补偿：沿视线方向推 %.4f m（相机 %s 位于 (%.3f, %.3f)）"
                          % (half, args.cam_link, cam[0], cam[1]))

        yaw = 2.0 * math.atan2(m.pose.orientation.z, m.pose.orientation.w)
        pos = [bx, by, bz + args.above]
        rpy = [math.pi, 0.0, yaw]
        args.pose = "%.4f,%.4f,%.4f" % tuple(pos)
        args.rpy = "180,0,%.2f" % math.degrees(yaw)
        print("检测到箱心：(%.4f, %.4f, %.4f)  yaw=%.1f°"
              % (bx, by, bz, math.degrees(yaw)))
        print("由此得到预抓取：(%.4f, %.4f, %.4f)  rpy=%s"
              % (pos[0], pos[1], pos[2], args.rpy))

    # ---- --ik：先把笛卡尔目标解成关节目标
    # 为什么要这一步：OMPL 对笛卡尔目标要在目标附近采样满足区域，6 自由度臂
    # 上很容易采不到（日志就是 "Unable to sample any valid states for goal tree"）。
    # 先 IK 成关节角再规划，等于把"采样"换成"一次解析解"，稳得多。
    if args.ik:
        quat = rpy_to_quat(*rpy)
        raw_vals = solve_ik(node, args, pos, quat, state)
        if raw_vals is None:
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(3)
        print("\nIK 原始解（避碰）：" + ", ".join("%s=%.4f" % (j, v)
                                              for j, v in zip(ARM_JOINTS, raw_vals)))
        vals = list(raw_vals)
        if not args.no_unwrap:
            # 每个关节单独平移 2π，位姿严格不变，但行程从"绕一大圈"变成"就近过去"。
            # KDL 只保证位姿对，不管离当前构型多远；不折角的话规划器要绕 195°/255°，
            # 实测 10 s 内搜不出轨迹（error_code=-6 TIMED_OUT）。
            vals = [v + 2 * math.pi * round((state[j] - v) / (2 * math.pi))
                    for j, v in zip(ARM_JOINTS, vals)]
            print("折到就近等价角：" + ", ".join("%s=%.4f" % (j, v)
                                             for j, v in zip(ARM_JOINTS, vals)))
            if not args.no_fk_check:
                pa = fk_check(node, args, raw_vals)
                pb = fk_check(node, args, vals)
                if pa and pb:
                    print("FK 自检：原始 (%.4f, %.4f, %.4f) / 折后 (%.4f, %.4f, %.4f)，"
                          "相距 %.4f m" % (pa[0], pa[1], pa[2], pb[0], pb[1], pb[2],
                                           math.dist(pa, pb)))
                    if math.dist(pa, pb) > 0.001:
                        print("【警告】折角后末端位置变了，说明这不是纯 2π 平移，别继续")
        args.joints = ",".join("%.6f" % v for v in vals)

    # ---- 组目标约束
    q = rpy_to_quat(*rpy)
    target = Pose()
    target.position.x, target.position.y, target.position.z = pos
    target.orientation.x, target.orientation.y = q[0], q[1]
    target.orientation.z, target.orientation.w = q[2], q[3]

    cons = Constraints()
    if args.joints:
        vals = [float(v) for v in args.joints.split(",")]
        if len(vals) != len(ARM_JOINTS):
            raise SystemExit("--joints 需要 6 个值，给了 %d 个" % len(vals))
        jcs = []
        for jn, v in zip(ARM_JOINTS, vals):
            jc = JointConstraint()
            jc.joint_name = jn
            jc.position = v
            jc.tolerance_above = args.j_tol
            jc.tolerance_below = args.j_tol
            jc.weight = 1.0
            jcs.append(jc)
        cons.joint_constraints = jcs
    else:
        pc = PositionConstraint()
        pc.header.frame_id = args.frame
        pc.link_name = args.link
        pc.constraint_region = BoundingVolume()
        pc.constraint_region.primitives = [SolidPrimitive()]
        pc.constraint_region.primitives[0].type = SolidPrimitive.SPHERE
        pc.constraint_region.primitives[0].dimensions = [args.tol_pos]
        pc.constraint_region.primitive_poses = [target]
        pc.weight = 1.0

        oc = OrientationConstraint()
        oc.header.frame_id = args.frame
        oc.link_name = args.link
        oc.orientation = target.orientation
        oc.absolute_x_axis_tolerance = args.tol_ang
        oc.absolute_y_axis_tolerance = args.tol_ang
        oc.absolute_z_axis_tolerance = args.tol_ang
        oc.weight = 1.0

        cons.position_constraints = [pc]
        cons.orientation_constraints = [oc]

    print("MotionPlanRequest 字段：%s" % ", ".join(fields(MotionPlanRequest())))
    print("PlanningOptions 字段：%s" % ", ".join(fields(PlanningOptions())))

    req = MotionPlanRequest()
    req.group_name = args.group
    req.goal_constraints = [cons]
    req.num_planning_attempts = 1        # 阶段 1 实测：>1 会把失败掩码成 99999
    if args.pipeline:
        if "pipeline_id" in fields(req):
            req.pipeline_id = args.pipeline
        else:
            print("注意：这版 MotionPlanRequest 没有 pipeline_id 字段，--pipeline 无效")
    req.allowed_planning_time = args.plan_time
    req.max_velocity_scaling_factor = args.vel
    req.max_acceleration_scaling_factor = args.acc
    # start_state：实测这台机器的 move_group 在转换**空** JointState 时会报
    # "Found empty JointState message" 然后在 0.00 s 退出（与目标类型无关）。
    # 所以把 /joint_states 的全量（含轮子）灌进去，is_diff=false 才是合法完整状态。
    if not args.no_start:
        req.start_state.joint_state.name = full["names"]
        req.start_state.joint_state.position = full["pos"]
        req.start_state.is_diff = False

    po = PlanningOptions()
    po.plan_only = bool(args.plan_only)
    po.look_around = False
    if not args.no_diff and "planning_scene_diff" in fields(po):
        po.planning_scene_diff.is_diff = True
        po.planning_scene_diff.robot_state.is_diff = True

    goal = MoveGroup.Goal()
    goal.request = req
    goal.planning_options = po

    print("\npipeline_id：%s" % (repr(req.pipeline_id) if "pipeline_id" in fields(req) else "无此字段"))
    print("start_state：%s；planning_scene_diff：%s"
          % ("显式全量 %d 个关节（is_diff=false）" % len(full["names"]) if not args.no_start
             else "留空（服务端用当前状态）",
             "不设" if args.no_diff else "is_diff=true 的空 diff"))
    if args.joints:
        print("\n目标：关节目标（容差 ±%.3f rad），plan_only=%s" % (args.j_tol, args.plan_only))
        for jn, v in zip(ARM_JOINTS, vals):
            print("  %-22s %.4f" % (jn, v))
        print("  对应笛卡尔参考（仅用于事后比对）：%s 于 %s 系 (%.3f, %.3f, %.3f)"
              % (args.link, args.frame, pos[0], pos[1], pos[2]))
    else:
        print("\n目标：%s 于 %s 系 (%.3f, %.3f, %.3f) rpy=(%.0f, %.0f, %.0f)，球半径 %.3f m，"
              "姿态容差 %.3f rad，plan_only=%s"
              % (args.link, args.frame, pos[0], pos[1], pos[2],
                 math.degrees(rpy[0]), math.degrees(rpy[1]), math.degrees(rpy[2]),
                 args.tol_pos, args.tol_ang, args.plan_only))

    cli = ActionClient(node, MoveGroup, "/move_action")
    if not cli.wait_for_server(timeout_sec=20.0):
        print("【失败】/move_action 不可用。move_group 起了吗？")
        node.destroy_node(); rclpy.shutdown(); sys.exit(2)

    t_start = time.time()
    fut = cli.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        print("【失败】目标被 move_group 拒绝")
        node.destroy_node(); rclpy.shutdown(); sys.exit(2)

    print("目标已发送（最多等 %.0f s；每 5 s 报一次进度和距目标距离）" % args.wait)
    res_fut = gh.get_result_async()
    last_note = 0.0
    arrived_n = 0
    while time.time() - t_start < args.wait:
        rclpy.spin_once(node, timeout_sec=0.2)
        if res_fut.done():
            break
        el = time.time() - t_start
        if el - last_note >= 5.0:
            last_note = el
            cur = look(args.frame, args.link, wait=0.5)
            if cur is None:
                print("  …%.0f s：TF 里还拿不到 %s，继续等" % (el, args.link))
                continue
            d = math.dist(cur[:3], pos)
            print("  …%.0f s：%s 距目标 %.4f m" % (el, args.link, d))
            if d <= max(args.tol_goal, 0.005):
                arrived_n += 1
            else:
                arrived_n = 0
            if arrived_n >= 2:
                print("  按状态判定：已到位，不等 action 结果了")
                break

    if not res_fut.done():
        print("\n【没等到 action 结果】%.0f s 内它没返回。" % args.wait)
        print("  仿真比实时慢时这是正常的（执行会被拖长），可加大 --wait")
        print("  若臂一直不动：物体卡住 / move_group 崩了 / 控制器 abort，查 tail -20 /tmp/moveit.log")
    # 实测坑：move_group 会把结果算出来、执行完，然后
    #   [ERROR] move_action_capability: Failed to send result: rclcpp_action: Failed to send result
    # 结果送不回来（RobotTrajectory 太大，走 DDS 失败），客户端就永远等。
    # 所以不能把"收到 action 结果"当唯一判据 —— 改用 TF/关节状态判定。
    wall = time.time() - t_start
    code = None
    planned = None
    executed = None
    if res_fut.done():
        result = res_fut.result().result
        code = result.error_code.val
        planned = result.planned_trajectory.joint_trajectory
        executed = result.executed_trajectory.joint_trajectory
        print("\n规划 error_code=%d（1=成功；-1=规划失败；-10=起始碰撞；-12=目标碰撞；"
              "-16=目标约束非法；-31=IK 无解）" % code)
        print("规划时长 %.2f s（墙上时间 %.2f s）" % (result.planning_time, wall))
        # executed_trajectory 通常是空的，执行细节在控制器侧；不能拿它判执行成败
        print("规划轨迹 %d 点，执行轨迹 %d 点（后者为空是正常的）"
              % (len(planned.points), len(executed.points)))
        if code != 1:
            print("【失败】规划失败（code=%d），后面的执行与位姿检查无意义。" % code)
            node.destroy_node(); rclpy.shutdown(); sys.exit(3)
        if len(planned.points) == 0:
            # 目标就等于当前位姿时 move_group 会返回"成功 + 空轨迹"。
            # 上一轮就是在这里被当成失败直接退出，导致后面的直线下降一步都没跑。
            print("  规划 0 点 = 臂已经在目标位姿上（不是失败），跳过执行，"
                  "直接从当前位姿走直线段")
    else:
        print("\n【警告】%.0f s 内没收到 action 结果 —— 服务端的日志里可能已经写着" % args.wait)
        print("        Solution was found and executed 和 SUCCEEDED，只是结果送不回来。")
        print("        下面改用 TF 与关节状态判定，别看 error_code。")

    # 0 点规划时没有轨迹可读，就把"当前状态"当参照，后面的偏差会算成 0°
    names = list(ARM_JOINTS)
    last = [state[j] for j in ARM_JOINTS]
    if planned is not None and planned.points:
        # ---- 问题 3：逐关节看规划轨迹首末点转了多少
        names = list(planned.joint_names)
        first = list(planned.points[0].positions)
        last = list(planned.points[-1].positions)
        print("\n规划轨迹逐关节（起点 -> 终点，箭头前为 raw 差，括号内为归一化差）：")
        for i, jn in enumerate(names):
            raw = math.degrees(last[i] - first[i])
            print("  %-22s %.3f -> %.3f   %+7.1f°  (%+7.1f°)"
                  % (jn, first[i], last[i], raw, wrap_deg(raw)))

        # 与"执行前实际关节"对比，才能看出是不是从当前构型出发
        print("\n相对执行前实际构型的变化：")
        for jn in ARM_JOINTS:
            if jn in names:
                i = names.index(jn)
                raw = math.degrees(last[i] - state[jn])
                print("  %-22s 实际 %.3f -> 目标 %.3f   %+7.1f°  (%+7.1f°)"
                      % (jn, state[jn], last[i], raw, wrap_deg(raw)))

    if args.plan_only:
        print("\n【plan_only】未执行，结束。")
        node.destroy_node(); rclpy.shutdown(); sys.exit(0)

    # ---- 执行后：位姿与底盘漂移
    time.sleep(args.settle)
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.05)
    base_after = look(args.frame, args.base_link, wait=5.0)
    if base_after is None:
        base_after = look(args.frame, "base_footprint", wait=3.0)
    tool_after = look(args.frame, args.link, wait=5.0)

    # 用 TF 的 parent 系表示，位置差取平移
    arrived_tf = None
    if tool_after is not None:
        dpos = math.dist(tool_after[:3], pos)
        dang = quat_angle(tool_after[3:7], q)
        arrived_tf = dpos < args.tol_goal
        print("\n执行后 %s：t=(%.4f, %.4f, %.4f)  位置误差 %.4f m，姿态误差 %.3f°"
              % (args.link, *tool_after[:3], dpos, dang))
    else:
        print("\n执行后 %s 的 TF 仍不可用，末端到位改用关节空间判定。" % args.link)

    # 不论 TF 能否用，都把最终关节状态和目标并排打出来 —— 这是执行器是否真的跟到位的直接证据
    final = {}

    def on_js_final(msg):
        for n, p in zip(msg.name, msg.position):
            if n in ARM_JOINTS:
                final[n] = p

    node.create_subscription(JointState, "/joint_states", on_js_final, 10)
    t0 = time.time()
    while len(final) < len(ARM_JOINTS) and time.time() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    jmax = 0.0
    print("\n目标关节 vs 实际关节：")
    for jn in ARM_JOINTS:
        if jn in names and jn in final:
            i = names.index(jn)
            d = wrap_deg(math.degrees(final[jn] - last[i]))
            jmax = max(jmax, abs(d))
            print("  %-22s 目标 %.4f  实际 %.4f  差 %+6.2f°" % (jn, last[i], final[jn], d))
    print("关节空间最大偏差 %.2f°" % jmax)

    drift = math.dist(base_after[:3], base_before[:3]) if base_after is not None else float("nan")
    print("底盘漂移：%.4f m（%s 前后平移差）" % (drift, args.base_link))

    cart = None
    dz_cart = args.cart_to - tool_after[2] if (args.cart_to is not None and tool_after is not None) \
        else -args.cart_drop
    if args.cart_drop > 0.0 or args.cart_to is not None:
        if tool_after is None:
            print("\n末端 TF 不可用，跳过直线段计算。")
        elif args.plan_only:
            print("\n--plan-only 下臂没动过，跳过直线段计算（它要求实体已在起点）。")
        else:
            cart = cart_move(node, args, tool_after, dz_cart,
                             "下降" if dz_cart < 0 else "上升")

    # ---- 执行直线下降（--cart-exec）----
    cart_exec = None
    if cart is not None and args.cart_exec:
        if cart[0] is None or cart[0] < 0.999:
            print("\n【拒绝执行】直线下降只走了 %.3f，半截轨迹不执行"
                  % (cart[0] if cart[0] is not None else -1.0))
        else:
            cart_exec = exec_traj(node, cart[2], "直线下降")
            if cart_exec:
                t_desc = look(args.frame, args.link, wait=6.0)
                if t_desc is not None:
                    aim = tool_after[2] + dz_cart
                    print("下降后 %s：t=(%.4f, %.4f, %.4f)（目标 z=%.4f，差 %.4f m）"
                          % (args.link, t_desc[0], t_desc[1], t_desc[2], aim,
                             abs(t_desc[2] - aim)))

    arrived = arrived_tf if arrived_tf is not None else (jmax < 3.0)
    if args.plan_only:
        exec_txt = "未执行"
    else:
        exec_txt = "成功" if code == 1 else "失败"
    cart_ok = True
    if args.cart_drop > 0.0 and cart is not None and cart[0] is not None:
        cart_ok = cart[0] >= 0.999          # 只走通一部分 = 没到位，不算通过
    ok = arrived and cart_ok and not args.plan_only and (code is None or code == 1)
    if args.cart_exec and (args.cart_drop > 0.0 or args.cart_to is not None):
        ok = ok and bool(cart_exec)
    plan_txt = "未收到结果" if code is None else ("成功" if code == 1 else "失败")
    print("\n判定：规划 %s，执行 %s，到位 %s（%s）"
          % (plan_txt,
             exec_txt,
             "通过" if arrived else "未通过",
             ("TF 位置阈值 %.3f m" % args.tol_goal) if arrived_tf is not None
             else "关节空间代理阈值 3.0°"))
    if cart is not None and cart[0] is not None:
        print("      直线下降可行比例 %.3f（%d 点）" % (cart[0], cart[1]))
        if cart[0] < 0.999:
            print("      直线下降 不完整：最后 %.3f m 走不通，末端停在半路 —— 这次不算到位"
                  % ((1.0 - cart[0]) * args.cart_drop))
            print("      （加场景前同一路径是 1.000；差别就是箱子现在在规划世界里）")
    if drift > 0.01:
        print("注意：底盘漂移 %.3f m > 1 cm —— 零速指令不锁位置，臂的反作用力矩推动了整车。"
              % drift)

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 4)


if __name__ == "__main__":
    main()

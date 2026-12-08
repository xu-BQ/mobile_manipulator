#!/usr/bin/env python3
"""绕过 MoveIt，直接给 joint_trajectory_controller 发一条轨迹。

为什么要绕过 MoveIt：
  执行链（控制器 + JSB + Gazebo 物理）和规划链（move_group 的参数与管线）是两件
  独立的事。move_group 那边还在排查时，先把执行链单独验掉：
    1. 控制器接受并完整跟踪一条轨迹吗（action 的 error_code + 逐关节误差）
    2. 末端真的到目标位姿了吗（TF tool0 实测）
    3. 臂动的时候底盘被推走多少（TF odom->base_link 前后差）
  这三条拿到，第 2 小步就有一半是可封板的，不必等 MoveIt。

轨迹怎么造：
  关节空间，余弦缓动（s(t) = t/T - sin(2πt/T)/2π），首末点速度为零 ——
  直接线性插值会在两端造成速度阶跃，控制器容易报 PATH_TOLERANCE_VIOLATED。
  header.stamp 用 0，表示"立即开始"，避免与 sim 时钟对不上。

用法：
  python3 tools/jtc_test.py                    # 走到等价就近解（119° 那条）
  python3 tools/jtc_test.py --joints "0.2699,-5.7799,-2.0488,6.2579,-1.5708,4.4425"
  python3 tools/jtc_test.py --duration 12      # 更慢
"""
import argparse
import math
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration, Time as MsgTime
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import tf2_ros

ARM_JOINTS = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
]
# 等价就近解（对应 tool0 于 odom 系 (0.45, 0, 0.40)，工具朝下）
DEFAULT_GOAL = [0.2699, 0.5033, -2.0488, -0.0253, -1.5708, -1.8407]

CTRL_CODES = {
    0: "SUCCESSFUL",
    -1: "INVALID_GOAL",
    -2: "INVALID_JOINTS",
    -3: "OLD_HEADER_TIMESTAMP",
    -4: "PATH_TOLERANCE_VIOLATED",
    -5: "GOAL_TOLERANCE_VIOLATED",
}


def wrap_deg(d):
    while d > 180.0:
        d -= 360.0
    while d <= -180.0:
        d += 360.0
    return d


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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--joints", default="", help="6 个关节角，逗号分隔；默认走向上就近解")
    ap.add_argument("--duration", type=float, default=8.0, help="轨迹时长（秒）")
    ap.add_argument("--n-points", type=int, default=60)
    ap.add_argument("--frame", default="odom")
    ap.add_argument("--pose", default="0.45,0.00,0.40", help="事后比对的参考位置")
    ap.add_argument("--rpy", default="180,0,0")
    ap.add_argument("--settle", type=float, default=2.0)
    ap.add_argument("--tol-goal", type=float, default=0.005, help="末端到位判定（米）")
    ap.add_argument("--tol-joint", type=float, default=1.0, help="单关节到位判定（度）")
    args = ap.parse_args()

    goal_q = [float(v) for v in (args.joints.split(",") if args.joints else DEFAULT_GOAL)]
    if len(goal_q) != 6:
        raise SystemExit("--joints 需要 6 个值")
    pos = [float(v) for v in args.pose.split(",")]
    qq = rpy_to_quat(*[math.radians(float(v)) for v in args.rpy.split(",")])

    rclpy.init()
    node = Node("jtc_test")
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)

    t0 = time.time()
    while time.time() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    cur = {}

    def on_js(msg):
        for n, p in zip(msg.name, msg.position):
            if n in ARM_JOINTS:
                cur[n] = p

    node.create_subscription(JointState, "/joint_states", on_js, 10)
    t0 = time.time()
    while len(cur) < 6 and time.time() - t0 < 10.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if len(cur) < 6:
        print("【失败】/joint_states 凑不齐 6 个臂关节")
        node.destroy_node(); rclpy.shutdown(); sys.exit(2)

    def look(parent, child, wait=8.0):
        t0 = time.time()
        while time.time() - t0 < wait:
            if buf.can_transform(parent, child, Time()):
                break
            rclpy.spin_once(node, timeout_sec=0.1)
        if not buf.can_transform(parent, child, Time()):
            print("【失败】TF 里没有 %s -> %s" % (parent, child))
            for line in buf.all_frames_as_yaml().splitlines():
                print("  " + line)
            return None
        tf = buf.lookup_transform(parent, child, Time())
        t = tf.transform.translation
        q = tf.transform.rotation
        return (t.x, t.y, t.z, q.x, q.y, q.z, q.w)

    base_before = look(args.frame, "base_link") or look(args.frame, "base_footprint")
    tool_before = look(args.frame, "tool0")
    if base_before is None or tool_before is None:
        node.destroy_node(); rclpy.shutdown(); sys.exit(2)
    print("执行前 base_link：t=(%.4f, %.4f, %.4f)" % base_before[:3])
    print("执行前 tool0    ：t=(%.4f, %.4f, %.4f)" % tool_before[:3])

    print("\n当前关节：" + ", ".join("%s=%.3f" % (j, cur[j]) for j in ARM_JOINTS))
    print("目标关节：" + ", ".join("%.3f" % v for v in goal_q))
    print("规划（人工）逐关节变化：")
    for jn, v in zip(ARM_JOINTS, goal_q):
        d = math.degrees(v - cur[jn])
        print("  %-22s %.3f -> %.3f   %+7.1f°  (%+7.1f°)" % (jn, cur[jn], v, d, wrap_deg(d)))

    # ---- 造轨迹（余弦缓动，首末速度为零）
    traj = JointTrajectory()
    traj.joint_names = list(ARM_JOINTS)
    traj.header.stamp = MsgTime()       # 全零 = 立即开始（用 builtin_interfaces/Time，不是 Duration）
    T, N = args.duration, args.n_points
    max_vel = 0.0
    for i in range(N + 1):
        t = T * i / N
        s = t / T - math.sin(2 * math.pi * t / T) / (2 * math.pi)
        vscale = (1 - math.cos(2 * math.pi * t / T)) / T
        pt = JointTrajectoryPoint()
        pt.positions = [cur[jn] + (goal_q[k] - cur[jn]) * s for k, jn in enumerate(ARM_JOINTS)]
        pt.velocities = [(goal_q[k] - cur[jn]) * vscale for k, jn in enumerate(ARM_JOINTS)]
        pt.time_from_start = Duration(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))
        for v in pt.velocities:
            max_vel = max(max_vel, abs(v))
        traj.points.append(pt)
    print("\n轨迹：%d 点 / %.1f s，峰值关节速度 %.3f rad/s" % (len(traj.points), T, max_vel))

    goal = FollowJointTrajectory.Goal()
    goal.trajectory = traj
    # 路径容差留空 = 不强制路径跟踪精度（首次验证没必要在这上面栽）；
    # 目标容差显式给 0.05 rad，否则控制器用自身默认 0，任何微小残差都判 -5。
    goal.path_tolerance = []
    goal.goal_tolerance = [
        JointTolerance(name=jn, position=0.05, velocity=0.05, acceleration=0.0)
        for jn in ARM_JOINTS
    ]
    goal.goal_time_tolerance = Duration(sec=2, nanosec=0)

    cli = ActionClient(node, FollowJointTrajectory,
                       "/joint_trajectory_controller/follow_joint_trajectory")
    if not cli.wait_for_server(timeout_sec=20.0):
        print("【失败】JTC 的 action 不可用")
        node.destroy_node(); rclpy.shutdown(); sys.exit(2)

    t_start = time.time()
    fut = cli.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        print("【失败】轨迹被控制器拒绝（goal 未被 accept）")
        node.destroy_node(); rclpy.shutdown(); sys.exit(2)

    rf = gh.get_result_async()
    while rclpy.ok() and not rf.done():
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.time() - t_start > T * 3 + 20:
            print("【失败】等结果超时")
            node.destroy_node(); rclpy.shutdown(); sys.exit(2)
    r = rf.result().result
    code = getattr(r, "error_code", None)
    print("\naction 结果：error_code=%s（%s）"
          % (code, CTRL_CODES.get(code, "未知")))
    es = getattr(r, "error_string", "")
    if es:
        print("error_string：%s" % es)
    print("墙上时间 %.2f s（轨迹时长 %.1f s）" % (time.time() - t_start, T))

    # ---- 执行后
    time.sleep(args.settle)
    for _ in range(30):
        rclpy.spin_once(node, timeout_sec=0.05)
    base_after = look(args.frame, "base_link", wait=4.0) or look(args.frame, "base_footprint", wait=2.0)
    tool_after = look(args.frame, "tool0", wait=4.0)

    fin = {}

    def on_js2(msg):
        for n, p in zip(msg.name, msg.position):
            if n in ARM_JOINTS:
                fin[n] = p

    node.create_subscription(JointState, "/joint_states", on_js2, 10)
    t0 = time.time()
    while len(fin) < 6 and time.time() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    jmax = 0.0
    print("\n目标关节 vs 实际关节：")
    for k, jn in enumerate(ARM_JOINTS):
        d = wrap_deg(math.degrees(fin[jn] - goal_q[k]))
        jmax = max(jmax, abs(d))
        print("  %-22s 目标 %.4f  实际 %.4f  差 %+6.2f°" % (jn, goal_q[k], fin[jn], d))
    print("关节空间最大偏差 %.2f°" % jmax)

    dpos = dang = None
    if tool_after is not None:
        dpos = math.dist(tool_after[:3], pos)
        dang = quat_angle(tool_after[3:7], qq)
        print("\n执行后 tool0：t=(%.4f, %.4f, %.4f)  位置误差 %.4f m，姿态误差 %.3f°"
              % (*tool_after[:3], dpos, dang))
    else:
        print("\n执行后 tool0 的 TF 不可用，末端到位只用关节空间判定。")

    drift = math.dist(base_after[:3], base_before[:3]) if base_after is not None else float("nan")
    print("底盘漂移：%.4f m（base_link 前后平移差）" % drift)

    ok = code == 0 and jmax < args.tol_joint and (dpos is None or dpos < args.tol_goal)
    print("\n判定：控制器 %s，关节到位 %s（阈值 %.1f°），末端 %s"
          % ("接受并完成" if code == 0 else "未完成",
             "通过" if jmax < args.tol_joint else "未通过", args.tol_joint,
             ("误差 %.4f m" % dpos) if dpos is not None else "未测"))
    if drift > 0.01:
        print("注意：底盘漂移 %.3f m > 1 cm —— 零速指令不锁位置，臂的反作用力矩推动了整车。"
              % drift)

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 4)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""两指夹爪测试：张开 / 合拢 / 单指 / 逐步扫。

为什么不走 MoveIt：夹爪挂在 tool0 之下，但规划组的链是 base_link→tool0，
MoveIt 不规划它。两指是 prismatic，joint 轴镜像（右手轴 -y），所以"张开/合拢"
对两指都用同一个 q，一条轨迹、同一个目标值即可。

几何（见 docs/0020）：
    y_left  = +0.0365 + q_left
    y_right = -0.0365 - q_right          # 轴镜像
    gap     = y_left - y_right - 2 * 0.006 = 0.061 + q_left + q_right

三种模式：
  --open / --close / --q X      两指同时到同一个 q
  --only left|right --q X       只动一侧，另一侧原地保持（用来查单边卡住）
  --sweep                       从当前位置按 --step 一步步降，逐步打印实际值

为什么要 --sweep：JTC 的 path tolerance 一旦被违反就会 abort，一次大步失败只留
一句话；拆成小步能把"第几步开始跟不上"暴露出来，而且小步不会立刻违反容差。
"""

import argparse
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from builtin_interfaces.msg import Duration as MsgDuration

from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

LEFT, RIGHT = "finger_left_joint", "finger_right_joint"
JOINTS = (LEFT, RIGHT)

HALF_Y = 0.0365          # 关节初始 y
HALF_T = 0.006           # 指片半厚
NEUTRAL_GAP = 2.0 * (HALF_Y - HALF_T)   # 0.061


def y_of(j, q):
    return (HALF_Y + q) if j == LEFT else (-HALF_Y - q)


def gap_of(qL, qR):
    return y_of(LEFT, qL) - y_of(RIGHT, qR) - 2.0 * HALF_T


def read(node):
    st = {}

    def cb(m):
        for n, p in zip(m.name, m.position):
            if n in JOINTS:
                st[n] = float(p)

    sub = node.create_subscription(JointState, "/joint_states", cb, 20)
    for _ in range(60):
        rclpy.spin_once(node, timeout_sec=0.1)
        if len(st) == len(JOINTS):
            break
    node.destroy_subscription(sub)
    return st


def read_effort(node):
    """读两指的实际受力（URDF 里给 finger 加了 state_interface=effort）。

    为什么要看这个数：夹住没有，本质是"法向力够不够撑起 0.15 kg"。
    位置读数只能说"停在 -0.0005"，可能是被箱面顶住，也可能是别的东西垫着。
    力是唯一直接证据：>1.5 N 才可能靠 mu=1.0 提起 0.15 kg。"""
    st = {}

    def cb(m):
        for n, e in zip(m.name, m.effort):
            if n in JOINTS:
                st[n] = float(e)

    sub = node.create_subscription(JointState, "/joint_states", cb, 20)
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.1)
        if len(st) == len(JOINTS):
            break
    node.destroy_subscription(sub)
    return st


def show_effort(node):
    eff = read_effort(node)
    if len(eff) != 2:
        print("  （/joint_states 里没有 effort，URDF 的 state_interface 没生效）")
        return
    print("  力 effort：left=%+.2f N  right=%+.2f N" % (eff[LEFT], eff[RIGHT]))


def show(tag, q):
    qL, qR = q[LEFT], q[RIGHT]
    print("%s  left=%+.4f (y=%+.4f)  right=%+.4f (y=%+.4f)  间隙 %.4f m"
          % (tag, qL, y_of(LEFT, qL), qR, y_of(RIGHT, qR), gap_of(qL, qR)))


def send(node, ac, cur, target, time_s, tol):
    """从 cur 平滑到 target（dict），返回 (error_code, error_string)。"""
    n_pts = 20
    traj = JointTrajectory()
    traj.joint_names = list(JOINTS)
    for k in range(1, n_pts + 1):
        s = k / float(n_pts)
        blend = s - math.sin(2.0 * math.pi * s) / (2.0 * math.pi)
        pt = JointTrajectoryPoint()
        pt.positions = [cur[j] + (target[j] - cur[j]) * blend for j in JOINTS]
        sec = time_s * s
        pt.time_from_start = MsgDuration(sec=int(sec), nanosec=int((sec % 1.0) * 1e9))
        traj.points.append(pt)

    goal = FollowJointTrajectory.Goal()
    goal.trajectory = traj
    for j in JOINTS:
        t = JointTolerance()
        t.name = j
        t.position = tol
        goal.goal_tolerance.append(t)
    goal.goal_time_tolerance = MsgDuration(sec=0, nanosec=500000000)

    fut = ac.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        return None, "goal 被拒（控制器 active 吗？）"

    rf = gh.get_result_async()
    rclpy.spin_until_future_complete(node, rf, timeout_sec=time_s + 20.0)
    res = rf.result()
    if res is None:
        return None, "等不到结果"
    return res.result.error_code, res.result.error_string


def main():
    ap = argparse.ArgumentParser(description="夹爪测试")
    ap.add_argument("--open", action="store_true",
                    help="工作张开 q=+0.022（不进 upper 限位）")
    ap.add_argument("--full-open", action="store_true",
                    help="全开 q=+0.030（= upper 限位。实测停在限位上后反向会卡，慎用）")
    ap.add_argument("--close", action="store_true", help="夹紧 q=-0.002")
    ap.add_argument("--q", type=float, default=None)
    ap.add_argument("--only", choices=["left", "right"], default=None,
                    help="只动一侧，另一侧保持当前位置")
    ap.add_argument("--sweep", action="store_true", help="按 --step 逐步往 --to 降")
    ap.add_argument("--to", type=float, default=-0.002, help="sweep 的终点 q")
    ap.add_argument("--step", type=float, default=0.005, help="sweep 每步 q 变化")
    ap.add_argument("--watch", action="store_true", help="只读状态")
    ap.add_argument("--action", default="/gripper_controller/follow_joint_trajectory")
    ap.add_argument("--time", type=float, default=2.0, help="单步轨迹时长")
    ap.add_argument("--tol", type=float, default=0.005, help="goal 位置容差")
    ap.add_argument("--wait", type=float, default=30.0)
    args = ap.parse_args()

    rclpy.init()
    node = Node("gripper_test_tool")

    ac = ActionClient(node, FollowJointTrajectory, args.action)
    if not ac.wait_for_server(timeout_sec=args.wait):
        print("【失败】没有 action %s —— gripper_controller 是 active 吗？" % args.action)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    cur = read(node)
    if len(cur) != 2:
        print("【失败】/joint_states 里没有两指")
        node.destroy_node()
        rclpy.shutdown()
        return 1
    show("当前", cur)

    if args.watch:
        show_effort(node)
        node.destroy_node()
        rclpy.shutdown()
        return 0

    if args.full_open:
        base_target = 0.030
    elif args.open:
        base_target = 0.022
    elif args.close:
        base_target = -0.002
    else:
        base_target = args.q

    if args.sweep:
        q = cur[LEFT]
        seq = []
        while q > args.to + 1e-9:
            q = max(args.to, q - args.step)
            seq.append(q)
        print("逐步扫：%s（每步 %.3f m，%.1f s）"
              % (["%.3f" % v for v in seq], args.step, args.time))
        for k, qv in enumerate(seq, 1):
            tgt = {LEFT: qv, RIGHT: qv}
            code, err = send(node, ac, cur, tgt, args.time, args.tol)
            cur = read(node)
            print("\n[第 %d 步] 指令 q=%+.4f → error_code=%s  %s"
                  % (k, qv, code, err or ""))
            show("  实际", cur)
            if code is None:
                break
        node.destroy_node()
        rclpy.shutdown()
        return 0

    if base_target is None:
        node.destroy_node()
        rclpy.shutdown()
        return 0

    tgt = {LEFT: base_target, RIGHT: base_target}
    if args.only:
        tgt = dict(cur)
        tgt[LEFT if args.only == "left" else RIGHT] = base_target
        print("单边模式：只动 %s" % args.only)

    print("目标：left=%+.4f  right=%+.4f（间隙 %.4f m），%.1f s"
          % (tgt[LEFT], tgt[RIGHT], gap_of(tgt[LEFT], tgt[RIGHT]), args.time))
    code, err = send(node, ac, cur, tgt, args.time, args.tol)
    print("\naction 结果：error_code=%s（0=SUCCESSFUL，-1=路径无效，-4=超时）" % code)
    if err:
        print("error_string: %s" % err)

    cur = read(node)
    show("实际", cur)
    show_effort(node)
    dev = max(abs(cur[j] - tgt[j]) for j in JOINTS)
    if dev <= args.tol:
        print("判定：到位（最大偏差 %.4f m）" % dev)
    else:
        print("判定：没到指令位置（最大偏差 %.4f m）")
        if args.close and cur[LEFT] > -0.0039 and cur[RIGHT] > -0.0039:
            print("      ↑ 合拢时被挡住 = 指间有东西（这才是「夹到」的样子）；"
                  "空场合拢应该到 -0.002")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())

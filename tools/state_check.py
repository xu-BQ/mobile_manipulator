#!/usr/bin/env python3
"""问 MoveIt：这个关节状态在碰撞世界里到底合不合法，以及撞到了谁。

为什么需要它：
  IK 的 -31 意思是"我试过的这些分支里找不到无碰撞解"，**不等于**"这个位姿一定碰撞"。
  KDL 每次只返回一个解，6 个种子就是 6 个分支；第 7 个分支没被试到，它可能干净。
  规划返回 1 也会受容差球与采样影响。`/check_state_validity` 的 valid 才是权威。

用法：
  python3 ~/tools/state_check.py --joints "-2.8717,-2.2464,-2.1646,0.3013,1.5708,-1.3009"
  python3 ~/tools/state_check.py --joints "0,-1.5708,0,-1.5708,0,0"    # home 对照
  python3 ~/tools/state_check.py                                      # 问当前状态
"""

import argparse
import sys

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotState

ARM_JOINTS = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
              "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")

# 服务类型。第一版写的 CheckStateValidity 是错的，实际叫 GetStateValidity。
CANDIDATES = [
    ("moveit_msgs/srv/GetStateValidity", "/check_state_validity"),
    ("moveit_msgs/srv/GetStateValidity", "/move_group/check_state_validity"),
    ("moveit_msgs/srv/CheckStateValidity", "/check_state_validity"),
]


def load_srv(type_str):
    pkg, kind, name = type_str.split("/")
    mod = __import__(pkg + "." + kind, fromlist=[name])
    return getattr(mod, name)


def fix_dash_joints(argv):
    """"--joints -2.87,..." 会被 argparse 当成另一个选项，改写成 --joints=-2.87,..."""
    out, i = [], 0
    while i < len(argv):
        a = argv[i]
        if a == "--joints" and i + 1 < len(argv):
            nxt = argv[i + 1]
            if nxt.startswith("-") and "," in nxt:
                out.append(a + "=" + nxt)
                i += 2
                continue
        out.append(a)
        i += 1
    return out


def parse_list(text, n, what):
    parts = [p for p in text.replace(" ", ",").split(",") if p]
    if len(parts) != n:
        raise SystemExit("%s 需要 %d 个数，收到 %d 个：%r" % (what, n, len(parts), text))
    return [float(p) for p in parts]


def main():
    ap = argparse.ArgumentParser(description="MoveIt 碰撞合法性探针")
    ap.add_argument("--joints", default="", help="6 个关节值；不给则用当前状态")
    ap.add_argument("--group", default="", help="可选：限定规划组")
    ap.add_argument("--wait", type=float, default=8.0, help="等 /joint_states 的上限")
    args = ap.parse_args(fix_dash_joints(sys.argv[1:]))

    rclpy.init()
    node = Node("state_check_tool")

    # 1) 取当前全部关节（含四个轮/万向轮），拼完整非 diff 的 RobotState
    cur = {}

    def js_cb(m):
        for n, p in zip(m.name, m.position):
            cur[n] = float(p)

    node.create_subscription(JointState, "/joint_states", js_cb, 20)
    deadline = node.get_clock().now() + Duration(seconds=args.wait)
    while rclpy.ok() and not cur:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.get_clock().now() > deadline:
            print("【失败】等不到 /joint_states")
            node.destroy_node()
            rclpy.shutdown()
            return 1

    names = sorted(cur.keys())
    print("当前关节 %d 个：%s" % (len(cur), ", ".join(names)))
    pos = [cur[n] for n in names]
    if args.joints:
        vals = parse_list(args.joints, 6, "--joints")
        d = dict(zip(names, pos))
        for j, v in zip(ARM_JOINTS, vals):
            if j not in d:
                print("【失败】/joint_states 里没有 %s" % j)
                node.destroy_node()
                rclpy.shutdown()
                return 1
            d[j] = v
        pos = [d[n] for n in names]
        print("改成：%s" % ", ".join("%s=%.4f" % (j, v) for j, v in zip(ARM_JOINTS, vals)))

    # 2) 按候选列表试服务（先试的等久一点，后面的快速略过）
    cls = cli = None
    for k, (type_str, srv_name) in enumerate(CANDIDATES):
        try:
            cand_cls = load_srv(type_str)
        except Exception:
            continue
        c = node.create_client(cand_cls, srv_name)
        if c.wait_for_service(timeout_sec=args.wait if k == 0 else 1.5):
            cls, cli = cand_cls, c
            print("用服务 %s（%s）" % (srv_name, type_str))
            break
    if cli is None:
        print("【失败】候选都不可用。先看这两条：")
        print("  ros2 service list | grep validity")
        print("  ros2 service type /check_state_validity")
        node.destroy_node()
        rclpy.shutdown()
        return 1

    # 3) 组装请求
    req = cls.Request()
    rs = RobotState()
    rs.joint_state.name = list(names)
    rs.joint_state.position = list(pos)
    rs.is_diff = False
    req.robot_state = rs
    if hasattr(req, "group_name") and args.group:
        req.group_name = args.group

    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
    res = fut.result()
    if res is None:
        print("【失败】调用无返回")
        node.destroy_node()
        rclpy.shutdown()
        return 1

    valid = bool(getattr(res, "valid", False))
    print("\nvalid = %s" % valid)

    contacts = list(getattr(res, "contacts", []) or [])
    if contacts:
        print("接触 %d 处（contact_body_1 ↔ contact_body_2）：" % len(contacts))
        for c in contacts[:10]:
            print("  %-22s ↔  %-16s  位置 (%.3f, %.3f, %.3f)"
                  % (str(getattr(c, "contact_body_1", "?")),
                     str(getattr(c, "contact_body_2", "?")),
                     c.position.x, c.position.y, c.position.z))
    elif not valid:
        print("（说撞了但没给 contacts —— 有些版本只在带 constraints 时才填）")

    if valid:
        print("→ 合法：这个关节状态没碰到任何物体")
    else:
        print("→ 撞了。看上面的 contact_body：哪一节 link 撞了什么")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""问 MoveIt 一句话：这个关节状态在碰撞世界里到底合不合法。

为什么需要它：
  IK 的 -31 意思是"我试过的这些分支里找不到无碰撞解"，**不等于**"这个位姿一定碰撞"。
  KDL 每次只返回一个解，6 个种子就是 6 个分支；第 7 个分支没被试到，它可能干净。
  规划返回 1 也会受容差球与采样影响。`/check_state_validity` 的 valid 才是权威。

用法：
  # 上一轮那组"tool0 落在箱心 (0.45,0,0.17)"的关节值
  python3 ~/tools/state_check.py --joints "-2.8717,-2.2464,-2.1646,0.3013,1.5708,-1.3009"
  # home 对照（应当 valid=True）
  python3 ~/tools/state_check.py --joints "0,-1.5708,0,-1.5708,0,0"
  # 不带 --joints 就是问"当前状态"
  python3 ~/tools/state_check.py
"""

import argparse
import sys

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration

from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotState

ARM_JOINTS = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
              "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")


def load_srv(type_str):
    """'moveit_msgs/srv/CheckStateValidity' -> 消息类。"""
    pkg, kind, name = type_str.split("/")
    mod = __import__(pkg + "." + kind, fromlist=[name])
    return getattr(mod, name)


def find_srv(node, contains):
    deadline = node.get_clock().now() + Duration(seconds=8.0)
    while rclpy.ok():
        for name, types in node.get_service_names_and_types():
            for t in types:
                if any(c in t for c in contains) and t.endswith("CheckStateValidity"):
                    return name, t
        if node.get_clock().now() > deadline:
            return None, None
        rclpy.spin_once(node, timeout_sec=0.2)
    return None, None


def parse_list(text, n, what):
    parts = [p for p in text.replace(" ", ",").split(",") if p]
    if len(parts) != n:
        raise SystemExit("%s 需要 %d 个数，收到 %d 个：%r" % (what, n, len(parts), text))
    return [float(p) for p in parts]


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


def main():
    ap = argparse.ArgumentParser(description="MoveIt 碰撞合法性探针")
    ap.add_argument("--joints", default="", help="6 个关节值（逗号分隔）；不给则用当前状态")
    ap.add_argument("--group", default="", help="可选：限定规划组")
    ap.add_argument("--wait", type=float, default=8.0, help="等服务与 /joint_states 的上限")
    args = ap.parse_args(fix_dash_joints(sys.argv[1:]))

    rclpy.init()
    node = Node("state_check_tool")

    # 1) 取当前全部关节（含轮子），拼一个完整、非 diff 的 RobotState
    cur = {}

    def js_cb(m):
        for n, p in zip(m.name, m.position):
            cur[n] = float(p)

    node.create_subscription(JointState, "/joint_states", js_cb, 20)
    deadline = node.get_clock().now() + Duration(seconds=args.wait)
    while rclpy.ok() and not cur:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.get_clock().now() > deadline:
            print("【失败】等不到 /joint_states（robot_state_publisher / 控制器在跑吗？）")
            node.destroy_node()
            rclpy.shutdown()
            return 1

    print("当前关节 %d 个：%s" % (len(cur), ", ".join(sorted(cur))))

    names = sorted(cur.keys())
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

    # 2) 找服务：直接试已知名字。
    #    上一版是遍历 get_service_names_and_types 再匹配类型，结果 8 s 内一次都没命中，
    #    而紧接着的兜底打印却看到了 /check_state_validity —— 图同步的时机问题，
    #    不值得为它加等待逻辑，直接按名字试更省事。
    srv_type = "moveit_msgs/srv/CheckStateValidity"
    try:
        cls = load_srv(srv_type)
    except Exception as exc:
        print("【失败】装不上 %s：%s" % (srv_type, exc))
        node.destroy_node()
        rclpy.shutdown()
        return 1

    cli = None
    for cand in ("/check_state_validity", "/move_group/check_state_validity"):
        c = node.create_client(cls, cand)
        if c.wait_for_service(timeout_sec=args.wait):
            cli = c
            print("用服务 %s（%s）" % (cand, srv_type))
            break
    if cli is None:
        print("【失败】/check_state_validity 与 /move_group/check_state_validity 都不在")
        node.destroy_node()
        rclpy.shutdown()
        return 1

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

    valid = bool(res.valid)
    print("\nvalid = %s" % valid)
    if valid:
        print("→ 这个状态在碰撞世界里是合法的（没碰到任何物体）")
        print("  若本意就是伸进箱体，那说明最低的碰撞几何没低到箱子里 ——")
        print("  没有夹爪时，能插进箱子多深不取决于 tool0，取决于腕部那几节的碰撞体。")
    else:
        print("→ 这个状态撞了（PlanState 里某个 link 与物体相交）")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())

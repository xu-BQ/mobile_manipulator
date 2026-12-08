#!/usr/bin/env python3
"""批量试 IK：给一串候选位姿，一次跑完，告诉你哪些有解、解在哪、解出来是否穿模。

为什么需要它：
  MoveIt 的 IK 服务在 avoid_collisions=True 时，只对**它算出的那一个解**做碰撞过滤，
  不会帮你换分支。所以"这个位姿能不能抓"不是靠猜，是把它丢进去问一次。
  一次问五个比问五次快 —— 每次都要等 /compute_ik 起来。

输出每行三段：error_code、解（6 个关节角，弧度）、FK 回算的位置/角度误差。
error_code：1=有解；-31=找不到无碰撞解；-18=link 名无效；-17=初始状态无效。

用法：
  python3 tools/ik_sweep.py --poses "0.30,0,0.60; 0.35,0,0.70; 0.40,0,0.55"
  python3 tools/ik_sweep.py --no-avoid --poses "0.45,0,0.40"   # 只看运动学，不管碰撞
"""
import argparse
import importlib
import math
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration as MsgDuration
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState

ARM_JOINTS = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
]


def fields(obj):
    return obj.get_fields_and_field_types()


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


def pick_nested(obj):
    for k, t in fields(obj).items():
        if t.split("/")[-1] == "IKRequest":
            return k
    for k, t in fields(obj).items():
        if "IKRequest" in t:
            return k
    raise SystemExit("%s 里找不到嵌的 IK 请求字段；%s"
                     % (type(obj).__name__, dump(obj)))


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


def rpy_to_quat(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def quat_angle(qa, qb):
    d = abs(sum(a * b for a, b in zip(qa, qb)))
    return math.degrees(2 * math.acos(max(-1.0, min(1.0, d))))

IK_CODES = {
    1: "OK",
    -31: "NO_IK_SOLUTION（无碰撞解）",
    -17: "INVALID_ROBOT_STATE",
    -18: "INVALID_LINK_NAME",
    -15: "INVALID_GROUP_NAME",
    -16: "INVALID_GOAL_CONSTRAINTS",
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--poses", required=True,
                    help="候选位姿，分号分隔，每个是 x,y,z（米）")
    ap.add_argument("--rpy", default="180,0,0", help="姿态 rpy（度），180,0,0=工具朝下")
    ap.add_argument("--frame", default="odom")
    ap.add_argument("--group", default="ur_manipulator")
    ap.add_argument("--link", default="tool0")
    ap.add_argument("--no-avoid", action="store_true", help="关碰撞过滤（只验运动学）")
    args = ap.parse_args()

    poses = []
    for chunk in args.poses.split(";"):
        chunk = chunk.strip()
        if not chunk:
            continue
        v = [float(t) for t in chunk.split(",")]
        if len(v) != 3:
            raise SystemExit("位姿 %r 不是三个数" % chunk)
        poses.append(v)
    rpy = [math.radians(float(v)) for v in args.rpy.split(",")]
    quat = rpy_to_quat(*rpy)

    rclpy.init()
    node = Node("ik_sweep")

    state = {}

    def on_js(msg):
        for n, p in zip(msg.name, msg.position):
            if n in ARM_JOINTS:
                state[n] = p

    node.create_subscription(JointState, "/joint_states", on_js, 10)
    t0 = time.time()
    while len(state) < len(ARM_JOINTS) and time.time() - t0 < 10.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if len(state) < len(ARM_JOINTS):
        print("【失败】/joint_states 里凑不齐 6 个臂关节（%d 个）" % len(state))
        sys.exit(2)
    print("当前臂关节：" + ", ".join("%s=%.3f" % (j, state[j]) for j in ARM_JOINTS))

    ik_name, ik_type = wait_service(node, "/compute_ik",
                                    ["GetPositionIK", "ComputeIK"])
    if ik_name is None:
        print("【失败】图里没有 IK 服务")
        sys.exit(2)
    print("IK 服务：%s（%s）" % (ik_name, ik_type))
    ik_cls = load_srv(ik_type)
    cli = node.create_client(ik_cls, ik_name)

    fk_name, fk_type = wait_service(node, "/compute_fk",
                                    ["GetPositionFK", "ComputeFK"])
    fk_cls = load_srv(fk_type) if fk_name else None
    fk_cli = node.create_client(fk_cls, fk_name) if fk_cls else None
    print("FK 服务：%s" % (fk_name or "（没有，跳过回算）"))

    js = JointState()
    js.name = list(ARM_JOINTS)
    js.position = [state[j] for j in ARM_JOINTS]

    print("\n避碰：%s   姿态 rpy=%s" % ("开" if not args.no_avoid else "关", args.rpy))
    print("%-26s %-8s %s" % ("目标 xyz", "code", "解 / 说明"))

    ok = []
    for pos in poses:
        ps = PoseStamped()
        ps.header.frame_id = args.frame
        ps.header.stamp = node.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = pos
        ps.pose.orientation.x, ps.pose.orientation.y = quat[0], quat[1]
        ps.pose.orientation.z, ps.pose.orientation.w = quat[2], quat[3]
        req = ik_cls.Request()
        ikr = getattr(req, pick_nested(req))
        setf(ikr, "group_name", args.group)
        setf(ikr, "ik_link_name", args.link)
        setf(ikr, "pose_stamped", ps)
        if "avoid_collisions" in fields(ikr):
            ikr.avoid_collisions = not args.no_avoid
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
        tag = "(%.3f,%.3f,%.3f)" % tuple(pos)
        if fut.result() is None:
            print("%-26s %-8s 调用无返回" % (tag, "?"))
            continue
        res = fut.result()
        ec = getf(res, "error_code")
        code = ec.val if ec is not None else None
        if code != 1:
            print("%-26s %-8s %s" % (tag, code, IK_CODES.get(code, "未知")))
            continue
        sol = res.solution.joint_state
        d = dict(zip(sol.name, sol.position))
        vals = [d.get(j, float("nan")) for j in ARM_JOINTS]
        print("%-26s %-8s %s" % (tag, code,
                                 ", ".join("%.4f" % v for v in vals)))

        # FK 回算：解是不是真的落在这个位姿上
        if fk_cli is not None:
            fk_req = fk_cls.Request()
            if "header" in fields(fk_req):
                fk_req.header.frame_id = args.frame
                fk_req.header.stamp = node.get_clock().now().to_msg()
            setf(fk_req, "fk_link_names", [args.link])
            setf(fk_req, "robot_state", res.solution)
            fk_fut = fk_cli.call_async(fk_req)
            rclpy.spin_until_future_complete(node, fk_fut, timeout_sec=10.0)
            fres = fk_fut.result()
            fposes = getf(fres, "pose_stamped") if fres is not None else None
            if fposes:
                fp = fposes[0].pose
                dpos = math.dist((fp.position.x, fp.position.y, fp.position.z), pos)
                dang = quat_angle((fp.orientation.x, fp.orientation.y,
                                   fp.orientation.z, fp.orientation.w), quat)
                print("%-26s %-8s 回算 t=(%.4f,%.4f,%.4f) 位置差 %.4f m 角度差 %.2f°"
                      % ("", "", fp.position.x, fp.position.y, fp.position.z,
                         dpos, dang))
                ok.append((pos, vals, dpos))

    print("\n有解 %d / %d 个。" % (len(ok), len(poses)))
    if ok:
        ok.sort(key=lambda t: t[2])
        print("按回算误差排序，最准的一个：")
        print("  --pose %s --ik        （或 --joints \"%s\"）"
              % ("%.3f,%.3f,%.3f" % tuple(ok[0][0]),
                 ",".join("%.6f" % v for v in ok[0][1])))

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

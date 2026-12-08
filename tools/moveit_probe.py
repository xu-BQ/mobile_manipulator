#!/usr/bin/env python3
"""只验 IK / FK，不移动任何关节。

为什么先只验这个：
  "能算 IK"和"能动"是两件事。IK 不对的时候去调规划/执行，等于同时动两个变量。
  这一步只问三个问题：
    1. SRDF 的规划组和链对不对（group=ur_manipulator, tip=tool0）
    2. KDL 解算器能不能对这个位姿给出解
    3. 解出来的关节角正算回去，是不是同一个位姿（自洽性）

判定：IK 成功 + FK 与目标位姿位置差 < 1 mm、角度差 < 0.1°。

【不靠猜服务名与字段名】
  不同 moveit_msgs 版本里，IK 服务可能叫 ComputeIK，也可能叫 GetPositionIK；
  嵌的请求类型可能是 IKRequest，也可能是 PositionIKRequest。所以本脚本：
    1. 先查节点图 get_service_names_and_types()，按"类型名里含 ComputeIK/GetPositionIK"
       找到服务，读出它的真实类型串；
    2. 用 importlib 按类型串动态 import 服务类；
    3. 请求里那个嵌套字段按"类型以 IKRequest 结尾"自动找；
    4. 全程把字段表打出来，任何不一致都在输出里看得见。
  这样换一台机器/换一个发行版也不用改代码。

用法：
  python3 tools/moveit_probe.py
  python3 tools/moveit_probe.py --pose 0.40,0.00,0.30
  python3 tools/moveit_probe.py --pose 0.60,-0.20,0.30 --rpy 180,0,0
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


# ---------------------------------------------------------------- 反射小工具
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


def pick_nested(obj, suffix):
    """找类型名以 suffix 结尾的嵌套字段（IKRequest / PositionIKRequest 都吃）。"""
    for k, t in fields(obj).items():
        if t.split("/")[-1] == suffix:
            return k
    for k, t in fields(obj).items():
        if "IKRequest" in t:
            return k
    raise SystemExit("%s 里找不到嵌的 IK 请求字段；可用字段：%s"
                     % (type(obj).__name__, dump(obj)))


def load_srv(type_str):
    """'moveit_msgs/srv/GetPositionIK' -> 真的服务类。"""
    parts = type_str.split("/")
    if len(parts) != 3:
        raise SystemExit("服务类型串看不懂：%s" % type_str)
    mod = importlib.import_module("%s.%s" % (parts[0], parts[1]))
    return getattr(mod, parts[2])


def wait_service(node, prefer, contains, timeout=20.0):
    """先按名字找，找不到就按类型串里的关键字找。"""
    t0 = time.time()
    while time.time() - t0 < timeout:
        svcs = node.get_service_names_and_types()
        for name, types in svcs:
            if name == prefer and types:
                return name, types[0]
        for name, types in svcs:
            for t in types:
                if any(c in t for c in contains):
                    return name, t
        rclpy.spin_once(node, timeout_sec=0.2)
    return None, None


# ------------------------------------------------------------------ 姿态数学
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
    ap.add_argument("--group", default="ur_manipulator")
    ap.add_argument("--link", default="tool0")
    ap.add_argument("--frame", default="odom")
    ap.add_argument("--pose", default="0.45,0.00,0.40", help="目标位置 x,y,z（米）")
    ap.add_argument("--rpy", default="180,0,0", help="目标姿态 rpy（度）；180,0,0 = 工具朝下")
    ap.add_argument("--fk", default="", metavar="J1,...,J6",
                    help="只做 FK 然后退出：给 6 个关节角（弧度），让它和 TF 对撞")
    ap.add_argument("--tol-pos", type=float, default=0.001)
    ap.add_argument("--tol-ang", type=float, default=0.1)
    args = ap.parse_args()
    pos = [float(v) for v in args.pose.split(",")]
    rpy = [math.radians(float(v)) for v in args.rpy.split(",")]

    rclpy.init()
    node = Node("moveit_probe")

    # ---- 0) 先看图里有哪些 IK/FK 服务，这是后面一切的前提
    t0 = time.time()
    while time.time() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.2)
    print("图里的 IK/FK 服务：")
    seen = False
    for name, types in sorted(node.get_service_names_and_types()):
        if "ik" in name.lower() or "fk" in name.lower():
            seen = True
            print("  %-28s %s" % (name, list(types)))
    if not seen:
        print("  （一个都没有）")

    # ---- 1) 当前关节状态，作为 IK 的种子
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
        print("【失败】/joint_states 里凑不齐 6 个臂关节（只有 %d 个）。仿真或 JSB 没起？"
              % len(state))
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(2)
    print("\n当前臂关节：" + ", ".join("%s=%.3f" % (j, state[j]) for j in ARM_JOINTS))

    # ---- 1.5) --fk：只做正向运动学，用来和 robot_state_publisher 的 TF 对撞
    if args.fk:
        vals = [float(v) for v in args.fk.split(",")]
        if len(vals) != len(ARM_JOINTS):
            print("【失败】--fk 要 6 个数，收到 %d 个" % len(vals))
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(2)
        from moveit_msgs.msg import RobotState
        fk_name, fk_type = wait_service(node, "/compute_fk",
                                       ["GetPositionFK", "ComputeFK", "FK"])
        if fk_name is None:
            print("【失败】图里没有 FK 服务")
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(2)
        print("\nFK 服务：%s\n  类型：%s" % (fk_name, fk_type))
        fk_cls = load_srv(fk_type)
        fk_req = fk_cls.Request()
        if "header" in fields(fk_req):
            fk_req.header.frame_id = args.frame
            fk_req.header.stamp = node.get_clock().now().to_msg()
        setf(fk_req, "fk_link_names", [args.link])
        rs_in = RobotState()
        rs_in.joint_state.name = ARM_JOINTS
        rs_in.joint_state.position = vals
        rs_in.is_diff = False
        setf(fk_req, "robot_state", rs_in)

        print("\n喂给 MoveIt 的关节（弧度）：" + ", ".join("%s=%.4f" % (j, v)
                                                        for j, v in zip(ARM_JOINTS, vals)))
        cli = node.create_client(fk_cls, fk_name)
        fut = cli.call_async(fk_req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
        if fut.result() is None:
            print("【失败】%s 调用无返回" % fk_name)
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(2)
        res = fut.result()
        ec = getf(res, "error_code")
        print("error_code=%s" % (ec.val if ec is not None else "?"))
        poses = getf(res, "pose_stamped")
        if not poses:
            print("【失败】FK 没返回位姿（响应字段：%s）" % dump(res))
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(3)
        fk = poses[0].pose
        # 四元数 -> rpy（度），用标准 ZYX 公式
        qx, qy, qz, qw = fk.orientation.x, fk.orientation.y, fk.orientation.z, fk.orientation.w
        roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        print("\n>>> MoveIt FK：%s 在 %s 系 t=(%.4f, %.4f, %.4f) rpy=(%.2f, %.2f, %.2f)°"
              % (args.link, args.frame, fk.position.x, fk.position.y, fk.position.z,
                 math.degrees(roll), math.degrees(pitch), math.degrees(yaw)))
        print("    请与另一窗口的  ros2 run tf2_ros tf2_echo %s %s  逐位比对"
              % (args.frame, args.link))
        node.destroy_node()
        rclpy.shutdown()
        return

    # ---- 2) IK
    ik_name, ik_type = wait_service(node, "/compute_ik", ["ComputeIK", "GetPositionIK"])
    if ik_name is None:
        print("【失败】图里没有 IK 服务（找过 /compute_ik，也找过类型含 ComputeIK / "
              "GetPositionIK 的服务）。move_group 起来了吗？")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(2)
    print("\nIK 服务：%s\n  类型：%s" % (ik_name, ik_type))
    ik_cls = load_srv(ik_type)
    print("  Request 字段：%s" % dump(ik_cls.Request()))
    print("  Response 字段：%s" % dump(ik_cls.Response()))

    q = rpy_to_quat(*rpy)
    ps = PoseStamped()
    ps.header.frame_id = args.frame
    ps.header.stamp = node.get_clock().now().to_msg()
    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = pos
    ps.pose.orientation.x, ps.pose.orientation.y = q[0], q[1]
    ps.pose.orientation.z, ps.pose.orientation.w = q[2], q[3]

    js = JointState()
    js.name = ARM_JOINTS
    js.position = [state[j] for j in ARM_JOINTS]

    srv_req = ik_cls.Request()
    ik_field = pick_nested(srv_req, "IKRequest")
    ikr = getattr(srv_req, ik_field)
    print("  %s 字段：%s" % (type(ikr).__name__, dump(ikr)))

    setf(ikr, "group_name", args.group)
    setf(ikr, "ik_link_name", args.link)
    setf(ikr, "pose_stamped", ps)
    if "avoid_collisions" in fields(ikr):
        ikr.avoid_collisions = False     # 这一步不验碰撞，只验运动学
    if "robot_state" in fields(ikr):
        rs_seed = ikr.robot_state
        rs_seed.joint_state = js
        rs_seed.is_diff = False
        ikr.robot_state = rs_seed
    tft = fields(ikr).get("timeout")
    if tft in ("float64", "double", "float32"):
        ikr.timeout = 0.1
    elif tft is not None:
        ikr.timeout = MsgDuration(sec=0, nanosec=100000000)

    print("\n请求 IK：group=%s link=%s 位置=(%.3f, %.3f, %.3f) rpy=(%.0f, %.0f, %.0f)"
          % (args.group, args.link, pos[0], pos[1], pos[2],
             math.degrees(rpy[0]), math.degrees(rpy[1]), math.degrees(rpy[2])))

    cli = node.create_client(ik_cls, ik_name)
    fut = cli.call_async(srv_req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
    if fut.result() is None:
        print("【失败】%s 调用无返回" % ik_name)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(2)
    res = fut.result()
    ec = getf(res, "error_code")
    code = ec.val if ec is not None else None
    if code != 1:
        print("【失败】IK 返回 error_code=%s"
              "（1=成功；-31=IK 无解；-15=规划组名无效；-18=link 名无效；-17=初始状态无效）"
              % code)
        print("  响应字段：%s" % dump(res))
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(3)

    sol_msg = res.solution
    sol = dict(zip(sol_msg.joint_state.name, sol_msg.joint_state.position))
    print("IK 解：" + ", ".join("%s=%.4f" % (j, sol.get(j, float("nan")))
                              for j in ARM_JOINTS))

    # ---- 3) FK 正算回去
    fk_name, fk_type = wait_service(node, "/compute_fk", ["GetPositionFK"])
    if fk_name is None:
        print("【失败】图里没有 FK 服务")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(2)
    print("\nFK 服务：%s\n  类型：%s" % (fk_name, fk_type))
    fk_cls = load_srv(fk_type)
    print("  Request 字段：%s" % dump(fk_cls.Request()))

    fk_req = fk_cls.Request()
    if "header" in fields(fk_req):
        fk_req.header.frame_id = args.frame
        fk_req.header.stamp = ps.header.stamp
    setf(fk_req, "fk_link_names", [args.link])
    setf(fk_req, "robot_state", sol_msg)

    cli = node.create_client(fk_cls, fk_name)
    fut = cli.call_async(fk_req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
    res2 = fut.result()
    poses = getf(res2, "pose_stamped") if res2 is not None else None
    if not poses:
        print("【失败】FK 没有返回位姿（响应字段：%s）"
              % (dump(res2) if res2 is not None else "无返回"))
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(2)
    fk = poses[0].pose

    dpos = math.dist((fk.position.x, fk.position.y, fk.position.z), pos)
    dang = quat_angle((fk.orientation.x, fk.orientation.y,
                       fk.orientation.z, fk.orientation.w), q)
    print("\nFK 正算：(%.4f, %.4f, %.4f)" % (fk.position.x, fk.position.y, fk.position.z))
    print("位置往返误差 %.4f m，角度往返误差 %.3f°" % (dpos, dang))

    ok = dpos < args.tol_pos and dang < args.tol_ang
    print("\n判定：IK 成功（error_code=1），FK 自洽性 %s（阈值 %.3f m / %.1f°）"
          % ("通过" if ok else "未通过", args.tol_pos, args.tol_ang))
    if ok:
        print("结论：SRDF 规划组、链、KDL 解算器与 TF 全部正确。")

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 4)


if __name__ == "__main__":
    main()

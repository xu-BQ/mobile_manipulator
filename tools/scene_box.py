#!/usr/bin/env python3
"""往 MoveIt 规划场景里放 / 删 / 查一个箱子（CollisionObject）。

为什么需要这一步：
  在此之前 MoveIt 完全不知道抓取箱的存在。`fraction=1.000` 的语义只是
  "机械臂自己不会撞自己"，不是"绕开了箱子"。把箱子作为 Box 加进
  planning scene 之后有两条可验证的事：
    * 规划到预抓取点（箱顶上方 0.12）应当仍然成功；
    * 规划到箱子内部（tool0 落 0.45,0,0.17）应当返回 -12（目标碰撞）。
  第二条是可证伪的判据 —— 加场景之前这个目标本来能规划成功。

用法：
  # 从检测话题读箱心（会做面→心补偿），写进场景
  python3 ~/tools/scene_box.py --from-topic --size 0.06,0.06,0.10
  # 用固定位姿
  python3 ~/tools/scene_box.py --pose 0.45,0,0.17 --size 0.06,0.06,0.10
  # 读回场景里这个物体的姿态与尺寸
  python3 ~/tools/scene_box.py --check
  # 删掉
  python3 ~/tools/scene_box.py --remove
"""

import argparse
import math
import re
import sys

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from geometry_msgs.msg import Pose, PoseStamped
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.msg import (CollisionObject, PlanningScene,
                             PlanningSceneComponents)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene

import tf2_ros


# ----------------------------------------------------------------- 小工具

def parse_floats(text, n, what):
    parts = [p for p in re.split(r"[,\s]+", str(text).strip()) if p]
    if len(parts) != n:
        raise SystemExit("%s 需要 %d 个数，收到 %d 个：%r"
                         % (what, n, len(parts), text))
    return [float(p) for p in parts]


def yaw_to_quat(yaw_rad):
    qz = math.sin(yaw_rad / 2.0)
    qw = math.cos(yaw_rad / 2.0)
    return 0.0, 0.0, qz, qw


def apply_tf(tf_msg, xyz, quat):
    """把 pose 从源坐标系变换到目标坐标系。"""
    import numpy as np
    t = tf_msg.transform.translation
    q = tf_msg.transform.rotation

    def qmul(a, b):
        ax, ay, az, aw = a
        bx, by, bz, bw = b
        return (aw * bx + ax * bw + ay * bz - az * by,
                aw * by - ax * bz + ay * bw + az * bx,
                aw * bz + ax * by - ay * bx + az * bw,
                aw * bw - ax * bx - ay * by - az * bz)

    def qrot(qq, v):
        qq_conj = (-qq[0], -qq[1], -qq[2], qq[3])
        r = qmul(qmul(qq, (v[0], v[1], v[2], 0.0)), qq_conj)
        return (r[0], r[1], r[2])

    src_q = (quat[0], quat[1], quat[2], quat[3])
    dst_q = qmul((q.x, q.y, q.z, q.w), src_q)
    rotated = qrot((q.x, q.y, q.z, q.w), (xyz[0], xyz[1], xyz[2]))
    out = (rotated[0] + t.x, rotated[1] + t.y, rotated[2] + t.z)
    return out, dst_q


# ------------------------------------------------------------------- 主体

class SceneBox(Node):
    def __init__(self, args):
        super().__init__("scene_box_tool")
        self.args = args
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.msg = None

    # ---- 从话题等一条 PoseStamped
    def grab_from_topic(self):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        self.msg = None

        def cb(m):
            self.msg = m

        qos = QoSProfile(depth=20)
        try:
            qos.reliability = ReliabilityPolicy.RELIABLE
        except Exception:
            pass
        self.create_subscription(PoseStamped, self.args.from_topic, cb, qos)

        deadline = self.get_clock().now() + Duration(seconds=self.args.wait)
        while rclpy.ok() and self.msg is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.get_clock().now() > deadline:
                raise SystemExit("等 %s 超时 %.1f s —— 检测节点在跑吗？"
                                 % (self.args.from_topic, self.args.wait))
        return self.msg

    def pose_from_source(self):
        """返回 (frame, xyz, quat)，已经做完面→心补偿与坐标变换。"""
        a = self.args

        if a.pose:
            xyz = parse_floats(a.pose, 3, "--pose")
            quat = yaw_to_quat(math.radians(a.yaw))
            src_frame = a.source_frame
        else:
            m = self.grab_from_topic()
            src_frame = m.header.frame_id.strip("/")
            xyz = [m.pose.position.x, m.pose.position.y, m.pose.position.z]
            q = m.pose.orientation
            quat = (q.x, q.y, q.z, q.w)
            yaw = 2.0 * math.atan2(q.z, q.w)
            print("收到检测：frame=%s  xyz=(%.4f, %.4f, %.4f)  yaw=%.1f°"
                  % (src_frame, xyz[0], xyz[1], xyz[2], math.degrees(yaw)))

            # 检测报的是可见面中心，箱心要沿视线方向往里推半个厚度
            if a.obj_depth > 0:
                cam = self.lookup(a.cam_link, src_frame)
                if cam is None:
                    print("【警告】%s 不在 TF 里，跳过面→心补偿" % a.cam_link)
                else:
                    dx, dy = xyz[0] - cam[0], xyz[1] - cam[1]
                    n = math.hypot(dx, dy)
                    if n > 1e-6:
                        half = a.obj_depth / 2.0
                        xyz[0] += half * dx / n
                        xyz[1] += half * dy / n
                        print("面→心补偿：沿视线方向推 %.4f m → 箱心 (%.4f, %.4f, %.4f)"
                              % (half, xyz[0], xyz[1], xyz[2]))

        if src_frame != a.frame:
            tf = self.lookup_tf(a.frame, src_frame)
            if tf is None:
                raise SystemExit("TF %s <- %s 拿不到，没法换到规划坐标系"
                                 % (a.frame, src_frame))
            xyz, quat = apply_tf(tf, xyz, quat)
            print("坐标 %s → %s：xyz=(%.4f, %.4f, %.4f)"
                  % (src_frame, a.frame, xyz[0], xyz[1], xyz[2]))

        return a.frame, xyz, quat

    def lookup(self, target, source):
        """拿 target <- source 的平移（只要位置）。"""
        tf = self.lookup_tf(target, source)
        if tf is None:
            return None
        t = tf.transform.translation
        return (t.x, t.y, t.z)

    def lookup_tf(self, target, source):
        deadline = self.get_clock().now() + Duration(seconds=3.0)
        while rclpy.ok():
            try:
                return self.tf_buffer.lookup_transform(target, source, Time())
            except Exception:
                if self.get_clock().now() > deadline:
                    return None
                rclpy.spin_once(self, timeout_sec=0.1)
        return None

    # ---- 组 CollisionObject
    def build_object(self, op):
        a = self.args
        frame, xyz, quat = self.pose_from_source()

        obj = CollisionObject()
        obj.header.frame_id = frame
        obj.id = a.id
        obj.operation = op

        if op == CollisionObject.ADD:
            prim = SolidPrimitive()
            prim.type = SolidPrimitive.BOX
            sx, sy, sz = parse_floats(a.size, 3, "--size")
            prim.dimensions = [sx, sy, sz]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = xyz
            pose.orientation.x, pose.orientation.y = quat[0], quat[1]
            pose.orientation.z, pose.orientation.w = quat[2], quat[3]
            obj.primitives.append(prim)
            obj.primitive_poses.append(pose)
            print("物体 %s：BOX %.3f × %.3f × %.3f @ (%.4f, %.4f, %.4f)"
                  % (a.id, sx, sy, sz, xyz[0], xyz[1], xyz[2]))
        return obj

    # ---- 写场景：优先服务，退而用话题
    def push(self, obj):
        if not self.args.use_topic:
            cli = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
            if cli.wait_for_service(timeout_sec=5.0):
                req = ApplyPlanningScene.Request()
                req.scene.is_diff = True
                req.scene.world.collision_objects.append(obj)
                fut = cli.call_async(req)
                rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
                res = fut.result()
                if res is None:
                    print("【失败】/apply_planning_scene 无响应")
                    return False
                print("apply_planning_scene 服务：success=%s" % res.success)
                return bool(res.success)
            print("/apply_planning_scene 服务不在（5 s），改用 /planning_scene 话题")
            self.args.use_topic = True

        pub = self.create_publisher(PlanningScene, "/planning_scene", 10)
        ps = PlanningScene()
        ps.is_diff = True
        ps.world.collision_objects.append(obj)
        for _ in range(5):
            pub.publish(ps)
            rclpy.spin_once(self, timeout_sec=0.2)
        print("已向 /planning_scene 发 5 条 diff（话题没有回执，用 --check 验证）")
        return None

    # ---- 读回
    def check(self):
        cli = self.create_client(GetPlanningScene, "/get_planning_scene")
        if not cli.wait_for_service(timeout_sec=5.0):
            print("【失败】/get_planning_scene 服务不在")
            return False
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        res = fut.result()
        if res is None:
            print("【失败】/get_planning_scene 无响应")
            return False

        objs = res.scene.world.collision_objects
        ids = [o.id for o in objs]
        print("场景里共 %d 个物体：%s" % (len(objs), ", ".join(ids) if ids else "(空)"))
        hit = [o for o in objs if o.id == self.args.id]
        if not hit:
            print("【没有】场景里找不到 id=%r" % self.args.id)
            return False
        o = hit[0]
        dims = list(o.primitives[0].dimensions) if o.primitives else []
        # MoveIt 把位姿存在物体级 pose 上，primitive_poses 会被归到局部坐标系，
        # 读回常常是 (0,0,0)。第一次就是因为打印了 primitive_poses 才误以为位置丢了。
        pose = o.pose.position
        print("读回 %s：frame=%s  dims=%s  xyz=(%.4f, %.4f, %.4f)"
              % (o.id, o.header.frame_id,
                 "[%.4f, %.4f, %.4f]" % tuple(dims) if len(dims) == 3 else dims,
                 pose.x, pose.y, pose.z))
        if o.primitive_poses:
            lp = o.primitive_poses[0].position
            if abs(lp.x) + abs(lp.y) + abs(lp.z) < 1e-9:
                print("        （primitive_poses 读回 0 属于正常：位姿在物体级 pose 上）")
        return True


# ------------------------------------------------------------------- 入口

def fix_dash_lists(argv):
    """"--pose -0.45,0,0.17" 会被 argparse 当成另一个选项，这里改写成 --pose=-0.45,..."""
    out, i = [], 0
    while i < len(argv):
        a = argv[i]
        if a in ("--pose", "--size") and i + 1 < len(argv):
            nxt = argv[i + 1]
            if nxt.startswith("-") and "," in nxt:
                out.append(a + "=" + nxt)
                i += 2
                continue
        out.append(a)
        i += 1
    return out


def main():
    ap = argparse.ArgumentParser(description="MoveIt 规划场景里的抓取箱")
    ap.add_argument("--id", default="grasp_box", help="场景里这个物体的 id")
    ap.add_argument("--size", default="0.06,0.06,0.10", help="BOX 三边（米）")
    ap.add_argument("--pose", default="", help="固定位姿 x,y,z")
    ap.add_argument("--yaw", type=float, default=0.0, help="固定位姿的 yaw（度）")
    ap.add_argument("--source-frame", default="odom", help="--pose 的坐标系")
    ap.add_argument("--frame", default="base_footprint",
                    help="写进场景用的坐标系（一般给 MoveIt 的规划坐标系）")
    ap.add_argument("--from-topic", nargs="?", const="/perception/target_pose",
                    default="/perception/target_pose",
                    help="从这条话题读目标位姿；不带值时默认 /perception/target_pose")
    ap.add_argument("--obj-depth", type=float, default=0.06,
                    help="物体沿视线方向的厚度，用于面→心补偿")
    ap.add_argument("--cam-link", default="camera_link")
    ap.add_argument("--wait", type=float, default=8.0, help="等检测消息的上限（秒）")
    ap.add_argument("--remove", action="store_true", help="从场景里删掉")
    ap.add_argument("--check", action="store_true", help="只读回，不改")
    ap.add_argument("--use-topic", action="store_true", help="强制用话题写")
    args, _ = ap.parse_known_args(fix_dash_lists(sys.argv[1:]))

    rclpy.init()
    node = SceneBox(args)
    ok = True
    try:
        if args.check:
            ok = node.check()
        else:
            op = CollisionObject.REMOVE if args.remove else CollisionObject.ADD
            obj = node.build_object(op)
            res = node.push(obj)
            if res is False:
                ok = False
            if args.remove:
                print("已请求删除 %s" % args.id)
            else:
                print("\n接下来验证：规划到箱心 (0.45, 0, 0.17) 应当返回 -12（目标碰撞）")
                print("  python3 ~/tools/arm_move_test.py --pose 0.450,0.000,0.170 "
                      "--ik --plan-only\n")
                node.check()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

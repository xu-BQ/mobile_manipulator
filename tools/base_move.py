#!/usr/bin/env python3
"""底盘闭环位移：读 TF `odom -> base_footprint`，P 控制发 `/diff_drive_controller/cmd_vel_unstamped`。

为什么不直接 `ros2 topic pub` 定时长：
  差速底盘在 Gazebo 里会打滑，定速定时长只能"大约"走对；而且控制器有
  `cmd_vel_timeout`（0.5 s），断流后还会多滑 5 cm。要"把箱子送到另一张桌子"
  这种任务，必须闭环 —— 拿里程计当尺子，误差到了才停。

两个动作：
  --forward 0.55     沿当前朝向直行 0.55 m（同时锁朝向）
  --rotate -90       原地转 -90°（负号=顺时针，+号=逆时针）

用法：
  python3 ~/tools/base_move.py --forward 0.55
  python3 ~/tools/base_move.py --rotate 90
"""

import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.time import Time

import tf2_ros


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def clamp(v, lim):
    return max(-lim, min(lim, v))


class Mover(Node):
    def __init__(self, args):
        super().__init__("base_move_tool")
        self.args = args
        self.buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.buf, self)
        self.pub = self.create_publisher(Twist, args.topic, 10)

    def pose(self, wait=6.0):
        """等 TF，返回 (x, y, yaw)。"""
        t0 = time.time()
        while time.time() - t0 < wait:
            if self.buf.can_transform(self.args.frame, self.args.child, Time()):
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        if not self.buf.can_transform(self.args.frame, self.args.child, Time()):
            print("【失败】TF 里没有 %s -> %s" % (self.args.frame, self.args.child))
            return None
        tf = self.buf.lookup_transform(self.args.frame, self.args.child, Time())
        t = tf.transform.translation
        return t.x, t.y, yaw_of(tf.transform.rotation)

    def send(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.pub.publish(msg)

    def stop(self):
        for _ in range(5):
            self.send(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    ap = argparse.ArgumentParser(description="底盘闭环直线/转向")
    ap.add_argument("--forward", type=float, default=None, help="直行距离（米，负=后退）")
    ap.add_argument("--rotate", type=float, default=None, help="原地转角（度，正=逆时针）")
    ap.add_argument("--topic", default="/diff_drive_controller/cmd_vel_unstamped")
    ap.add_argument("--frame", default="odom")
    ap.add_argument("--child", default="base_footprint")
    ap.add_argument("--speed", type=float, default=0.15, help="最大线速度（m/s）")
    ap.add_argument("--wmax", type=float, default=0.6, help="最大角速度（rad/s）")
    ap.add_argument("--tol", type=float, default=0.010, help="位置停止阈值（米）")
    ap.add_argument("--ytol", type=float, default=0.010, help="朝向停止阈值（弧度）")
    ap.add_argument("--max-time", type=float, default=40.0)
    args = ap.parse_args()

    if (args.forward is None) == (args.rotate is None):
        print("【失败】--forward 与 --rotate 必须二选一")
        return 2

    rclpy.init()
    node = Mover(args)
    p0 = node.pose()
    if p0 is None:
        node.destroy_node(); rclpy.shutdown(); return 2
    x0, y0, th0 = p0
    print("起点：x=%.4f y=%.4f yaw=%.1f°" % (x0, y0, math.degrees(th0)))

    if args.rotate is not None:
        want = math.radians(args.rotate)
        target_th = wrap(th0 + want)
        mode = "rotate"
        print("目标：原地转 %+.1f°（终态 yaw=%.1f°）" % (args.rotate, math.degrees(target_th)))
    else:
        target_th = th0
        tx = x0 + args.forward * math.cos(th0)
        ty = y0 + args.forward * math.sin(th0)
        mode = "forward"
        print("目标：沿 yaw=%.1f° 走 %.3f m → (%.4f, %.4f)"
              % (math.degrees(th0), args.forward, tx, ty))

    t_start = time.time()
    settled = 0
    last = (x0, y0, th0)
    while time.time() - t_start < args.max_time:
        p = node.pose(wait=2.0)
        if p is None:
            break
        x, y, th = p
        last = p
        if mode == "rotate":
            err = wrap(target_th - th)
            v, w = 0.0, clamp(1.2 * err, args.wmax)
            done = abs(err) < args.ytol
        else:
            ex = (tx - x) * math.cos(th0) + (ty - y) * math.sin(th0)
            ey = -(tx - x) * math.sin(th0) + (ty - y) * math.cos(th0)
            err = wrap(target_th - th)
            v = clamp(1.2 * ex, args.speed)
            w = clamp(1.5 * err + 0.9 * ey, args.wmax)
            done = abs(ex) < args.tol and abs(err) < args.ytol
        if done:
            settled += 1
            node.send(0.0, 0.0)
            if settled >= 5:              # 连续 5 拍都在阈值内才算停稳
                break
        else:
            settled = 0
            node.send(v, w)
        rclpy.spin_once(node, timeout_sec=0.05)

    node.stop()
    for _ in range(10):
        node.send(0.0, 0.0)
        rclpy.spin_once(node, timeout_sec=0.05)

    p1 = node.pose(wait=2.0) or last
    x1, y1, th1 = p1
    moved = math.dist((x0, y0), (x1, y1))
    dyaw = math.degrees(wrap(th1 - th0))
    print("\n终点：x=%.4f y=%.4f yaw=%.1f°" % (x1, y1, math.degrees(th1)))
    print("实际位移 %.4f m（目标 %.4f m，差 %.4f m）"
          % (moved, abs(args.forward) if mode == "forward" else 0.0,
             abs(moved - abs(args.forward)) if mode == "forward" else moved))
    print("实际转角 %+.1f°（目标 %+.1f°，差 %.1f°）"
          % (dyaw, args.rotate if mode == "rotate" else 0.0,
             abs(dyaw - (args.rotate if mode == "rotate" else 0.0))))
    if mode == "forward":
        ex = math.dist((x1, y1), (tx, ty))
        print("终点到位误差 %.4f m" % ex)
        ok = ex < 0.02 and abs(dyaw) < 2.0
    else:
        er = abs(dyaw - args.rotate)
        ok = er < 2.0
    print("判定：%s" % ("通过" if ok else "未通过（>2 cm / >2°）"))

    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 4


if __name__ == "__main__":
    sys.exit(main())

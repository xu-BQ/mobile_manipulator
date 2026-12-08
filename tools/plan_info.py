#!/usr/bin/env python3
"""抓一帧 /plan（Nav2 规划出的路径），算长度和"离指定点最近多远"。

用法（先起栈，再另起一条命令发目标）：
    python3 ~/tools/plan_info.py 1.5 0.8

用途：证明规划出的路径确实绕开了障碍物，而不是碰巧一路上没东西。
"""

import math
import sys

import rclpy
from nav_msgs.msg import Path
from rclpy.node import Node


class Probe(Node):
    def __init__(self):
        super().__init__("plan_probe")
        self.msg = None
        self.create_subscription(Path, "/plan", self.cb, 10)

    def cb(self, msg):
        if self.msg is None:
            self.msg = msg


def main():
    if len(sys.argv) < 3:
        print("用法: python3 plan_info.py X Y")
        return 1

    tx = float(sys.argv[1])
    ty = float(sys.argv[2])

    rclpy.init()
    node = Probe()

    waited = 0.0
    while rclpy.ok() and node.msg is None and waited < 25.0:
        rclpy.spin_once(node, timeout_sec=0.5)
        waited += 0.5

    if node.msg is None:
        print("ERROR: 25 秒内没收到 /plan（规划器没出路径）")
        node.destroy_node()
        rclpy.shutdown()
        return 2

    m = node.msg
    pts = [(p.pose.position.x, p.pose.position.y) for p in m.poses]

    length = sum(
        math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        for i in range(len(pts) - 1)
    )

    dists = [(math.hypot(x - tx, y - ty), i, x, y) for i, (x, y) in enumerate(pts)]
    nearest = min(dists)

    print("frame_id=%s  poses=%d  path_length=%.2f m" % (m.header.frame_id, len(pts), length))
    print(
        "参考点 (%.2f, %.2f)  最近距离 = %.3f m，出现在第 %d 个点 (%.2f, %.2f)"
        % (tx, ty, nearest[0], nearest[1], nearest[2], nearest[3])
    )

    step = max(1, len(pts) // 12)
    print("路径采样: " + " ".join("(%.2f,%.2f)" % (x, y) for x, y in pts[::step]))

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())

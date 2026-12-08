#!/usr/bin/env python3
"""订阅一帧 /scan，按 10 度分扇区统计距离，用来定位遮挡扇区。

用法（先起 base_gazebo.launch.py，/scan 有数据时）：
    python3 ~/tools/scan_report.py
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Probe(Node):
    def __init__(self):
        super().__init__("scan_probe")
        self.msg = None
        self.create_subscription(LaserScan, "/scan", self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        if self.msg is None:
            self.msg = msg


def main():
    rclpy.init()
    node = Probe()
    while rclpy.ok() and node.msg is None:
        rclpy.spin_once(node, timeout_sec=0.5)

    m = node.msg
    print("frame_id=%s  n=%d  angle_inc=%.6f" % (m.frame_id, len(m.ranges), m.angle_increment))
    print("angle_min=%.4f  angle_max=%.4f  range=[%.2f, %.2f]" % (m.angle_min, m.angle_max, m.range_min, m.range_max))
    print("")
    print("扇区        条数   最小     平均     最大    判读")
    print("-" * 62)

    bins = [[] for _ in range(36)]
    for i, r in enumerate(m.ranges):
        a = m.angle_min + i * m.angle_increment
        k = int((a + math.pi) / (2 * math.pi) * 36) % 36
        bins[k].append((a, r))

    blocked = 0
    far = 0
    for k in range(36):
        lo = -180 + k * 10
        vals = [(a, r) for a, r in bins[k] if math.isfinite(r)]
        if not vals:
            print("%+5d..%+5d  none" % (lo, lo + 10))
            continue
        rs = [r for _, r in vals]
        mn, mx = min(rs), max(rs)
        avg = sum(rs) / len(rs)
        if mn < 0.30:
            tag = "<< 有近距自撞点(遮挡)"
            blocked += 1
        elif avg > 2.5:
            tag = "看到墙/远处"
            far += 1
        else:
            tag = "中等距离"
        print("%+5d..%+5d  %4d  %6.3f  %7.3f  %7.3f  %s" % (lo, lo + 10, len(vals), mn, avg, mx, tag))

    print("-" * 62)
    print("含近距自撞点(<0.30m) 的扇区数: %d / 36" % blocked)
    print("平均距离 > 2.5m 的扇区数: %d / 36" % far)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

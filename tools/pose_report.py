#!/usr/bin/env python3
"""订阅检测节点发布的目标位姿，跟场景真值对账。

真值是写死在脚本里的常量，不是从任何话题读来的 —— 这才是"对账"。
（如果真值也从系统里拿，就变成"自己跟自己比"，没有意义。）

用法：
  python3 pose_report.py                    # 默认 10 s
  python3 pose_report.py --duration 20
  python3 pose_report.py --truth 1.05,-0.30,0.05

判读口径：
  平均误差 < 0.02 m  → 检测 + 反投影 + TF 链路可用
  抖动（标准差）< 0.005 m → 稳定，可用于后续抓取
  yaw 不参与判定：目标是立方体，绕竖直轴旋转对称，朝向本来就不唯一。
"""
import argparse
import math
import statistics
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", default="/perception/target_pose")
    ap.add_argument("--truth", default="1.05,-0.30,0.05",
                    help="目标【可见表面中心】的真值 x,y,z（米）")
    ap.add_argument("--duration", type=float, default=10.0)
    ap.add_argument("--tol", type=float, default=0.02)
    ap.add_argument("--tol-std", type=float, default=0.005)
    args = ap.parse_args()
    truth = [float(v) for v in args.truth.split(",")]

    rclpy.init()
    node = Node("pose_report")

    samples = []
    frames = set()
    stamps = []

    def on_pose(msg):
        p = msg.pose.position
        samples.append((p.x, p.y, p.z))
        frames.add(msg.header.frame_id)
        stamps.append(time.time())

    node.create_subscription(PoseStamped, args.topic, on_pose, 10)

    print("监听 %s，%g s，真值 (%.2f, %.2f, %.2f)"
          % (args.topic, args.duration, *truth))
    t0 = time.time()
    while time.time() - t0 < args.duration:
        rclpy.spin_once(node, timeout_sec=0.05)

    n = len(samples)
    if n == 0:
        print("\n【0 样本】没收到任何位姿。按这两步分开查：")
        print("  1) 检测节点有没有收到同步帧？看它的日志：帧号在涨 = 同步 OK；")
        print("     帧号一直是 0 = 三路消息没同步上（QoS 或时间戳问题）。")
        print("  2) 帧号在涨但没有目标？说明颜色阈值没命中，先确认 RGB 图不是黑的。")
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(2)

    dt = stamps[-1] - stamps[0]
    rate = (n - 1) / dt if dt > 0 else 0.0
    mean = [statistics.mean(s[i] for s in samples) for i in range(3)]
    std = [statistics.stdev([s[i] for s in samples]) if n > 1 else 0.0
           for i in range(3)]
    errs = [math.dist(s, truth) for s in samples]

    print("\n样本 %d 帧，时长 %.1f s，平均 %.1f Hz" % (n, dt, rate))
    print("frame_id：%s" % ("、".join(sorted(frames)) if frames else "（空）"))
    print("\n            x        y        z")
    print("真值   %8.4f %8.4f %8.4f" % tuple(truth))
    print("均值   %8.4f %8.4f %8.4f" % tuple(mean))
    print("标准差 %8.4f %8.4f %8.4f" % tuple(std))
    print("偏差   %8.4f %8.4f %8.4f" % tuple(mean[i] - truth[i] for i in range(3)))

    print("\n三维误差：平均 %.4f m，最大 %.4f m，最小 %.4f m"
          % (statistics.mean(errs), max(errs), min(errs)))

    ok_pos = statistics.mean(errs) < args.tol
    ok_std = max(std) < args.tol_std
    print("\n判定：位置 %s（阈值 %.3f m）；稳定性 %s（阈值 %.3f m）"
          % ("通过" if ok_pos else "未通过", args.tol,
             "通过" if ok_std else "未通过", args.tol_std))
    if ok_pos and ok_std:
        print("结论：检测 → 反投影 → TF 链路可用，抖动在毫米级。")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

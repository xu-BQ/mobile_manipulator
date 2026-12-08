#!/usr/bin/env python3
"""深度 + 内参体检：一眼判断「深度到底是不是米制」

用法：
  python3 depth_check.py --image /cam/depth_image --info /cam/camera_info

它会打印：
  - header（frame_id / 尺寸 / 编码 / step）
  - 有效与无效像素数（0 和 nan 都算无效，这是深度图的常规约定）
  - min / max / mean / 中位数
  - 中心像素值
  - 中心行剖面（沿一整行取样，能直接看出"墙在哪、物体在哪")
  - 3x3 网格
  - CameraInfo 的 fx / fy / cx / cy（有才打印）
最后给一句判定：是不是米制。
"""
import argparse
import array
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

BITS = {"32FC1": ("f", 4, 1.0), "16UC1": ("H", 2, 0.001)}


def grab(node, topic, mtype, timeout=10.0):
    slot = {}
    sub = node.create_subscription(
        mtype, topic, lambda m: slot.setdefault("m", m), qos_profile_sensor_data)
    t0 = time.time()
    while "m" not in slot and time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    return slot.get("m")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", required=True, help="深度图话题")
    ap.add_argument("--info", default="", help="CameraInfo 话题，可省略")
    args = ap.parse_args()

    rclpy.init()
    node = Node("depth_check")

    msg = grab(node, args.image, Image)
    if msg is None:
        print("%s 在 10 s 内没有消息 —— 话题不存在，或传感器没实例化" % args.image)
        node.destroy_node()
        rclpy.shutdown()
        return

    print("[Image] %s" % args.image)
    print("  frame_id=%s  size=%dx%d  encoding=%s  step=%d"
          % (msg.header.frame_id, msg.width, msg.height, msg.encoding, msg.step))

    spec = BITS.get(msg.encoding)
    if spec is None:
        print("  编码 %s 不在已知集合 %s 里，无法按深度解释"
              % (msg.encoding, list(BITS.keys())))
        node.destroy_node()
        rclpy.shutdown()
        return

    fmt, bpx, unit = spec
    if msg.step != msg.width * bpx:
        print("  !! step=%d 与 width*bpx=%d 不符，可能存在行填充"
              % (msg.step, msg.width * bpx))
        node.destroy_node()
        rclpy.shutdown()
        return

    rows = []
    for r in range(msg.height):
        off = r * msg.step
        rows.append([v * unit for v in
                     array.array(fmt, msg.data[off:off + msg.width * bpx])])

    h, w = len(rows), len(rows[0])
    vals, bad = [], 0
    for row in rows:
        for v in row:
            if v != v or v == float("inf") or v == float("-inf") or v <= 0.0:
                bad += 1
            else:
                vals.append(v)
    vals.sort()
    print("  有效 %d / %d   无效(0 或 nan 或 inf) %d" % (len(vals), w * h, bad))
    if vals:
        print("  min=%.4f  max=%.4f  mean=%.4f  p50=%.4f"
              % (vals[0], vals[-1], sum(vals) / len(vals), vals[len(vals) // 2]))

    print("  center(%d,%d) = %.4f" % (w // 2, h // 2, rows[h // 2][w // 2]))

    step_u = max(1, w // 20)
    print("  中心行剖面（每 %d 列取一个）：" % step_u)
    print("    " + "  ".join("%d:%.3f" % (u, rows[h // 2][u])
                             for u in range(0, w, step_u)))

    print("  3x3 网格：")
    for v in (h // 4, h // 2, 3 * h // 4):
        print("    v%-3d  " % v + "  ".join(
            "u%-4d=%.4f" % (u, rows[v][u]) for u in (w // 4, w // 2, 3 * w // 4)))

    c = rows[h // 2][w // 2]
    if 0.02 < c < 50.0:
        print("  >>> 中心值 %.3f 落在 0.02~50 之间：看起来是米制深度" % c)
    elif vals and vals[-1] <= 255.5:
        print("  >>> 全图 <= 255.5：看起来是 0~255 量化，不是米制 —— 这条路不能用")
    else:
        print("  >>> 既不像米制也不像 0~255，需要看原始字节")

    if args.info:
        info = grab(node, args.info, CameraInfo, timeout=6.0)
        print("\n[CameraInfo] %s" % args.info)
        if info is None:
            print("  6 s 内没有消息 —— 这个传感器不发内参，fx 只能按 hfov 自算")
        else:
            print("  frame_id=%s  size=%dx%d  distortion=%s"
                  % (info.header.frame_id, info.width, info.height,
                     info.distortion_model))
            if len(info.k) >= 6:
                print("  fx=%.4f  fy=%.4f  cx=%.4f  cy=%.4f"
                      % (info.k[0], info.k[4], info.k[2], info.k[5]))
            else:
                print("  K 为空")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

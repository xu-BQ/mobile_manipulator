#!/usr/bin/env python3
"""相机体检 + 标定块实测

用法：
  python3 camera_probe.py            # 打印每路相机话题的 header / 编码 / 数值范围
  python3 camera_probe.py --calib    # 额外分析深度图里标定块的正面像素宽度，反算 fx

前提：
  - 机器人由 base_gazebo.launch.py 生成在世界原点（-z 0.0，x=y=0）
  - 标定块 calib_pillars.sdf 已用 create -file 生成

【踩过的坑，写在这里防止再犯】
  rclpy 把 Image.data / PointCloud2.data 交回来的是一个「字节序列」对象。
  array.array("f", 它) 不是「每 4 字节打成一个浮点」，而是把**每个字节**当成
  一个浮点数转换。结果 640x480 的深度图会变成 2560x480 个 0~255 的数，看起来
  极像「深度被量化成 8 bit」。必须先用 bytes(...) 转成真字节串，array 才会按
  4 字节一组打包。这个错曾让我误判「整条深度链路坏了」，并白跑了一轮标定。
"""
import argparse
import array
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

# 相机安装位置（机器人底座在世界原点，base_chassis 抬到 z=0.10）
CAM_X = 0.19
CAM_Z = 0.17

# 标定块真值：(名字, 宽度 m, y 中心 m, 前表面 x m)
TRUTHS = [
    ("small", 0.10, -0.60, 1.60),
    ("mid",   0.20, -0.15, 1.60),
    ("big",   0.40,  0.30, 1.60),
]

BITS = {"32FC1": ("f", 4, 1.0), "16UC1": ("H", 2, 0.001)}


def grab(node, topic, mtype, timeout=8.0):
    slot = {}
    sub = node.create_subscription(
        mtype, topic, lambda m: slot.setdefault("m", m), qos_profile_sensor_data)
    t0 = time.time()
    while "m" not in slot and time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    return slot.get("m")


def to_grid(msg):
    """Image -> [[float]]，单位米。非深度编码返回 None。

    关键：data 必须先 bytes()，否则 array 会逐字节当浮点读。
    """
    spec = BITS.get(msg.encoding)
    if spec is None:
        return None
    fmt, bpx, unit = spec
    data = bytes(msg.data)
    if len(data) != msg.step * msg.height:
        print("  !! data=%d 字节 != step*height=%d" % (len(data), msg.step * msg.height))
        return None
    if msg.step != msg.width * bpx:
        print("  !! step=%d != width*bpx=%d，有行填充，本脚本不兼容"
              % (msg.step, msg.width * bpx))
        return None
    rows = []
    for r in range(msg.height):
        off = r * msg.step
        chunk = array.array(fmt, data[off:off + msg.width * bpx])
        rows.append([v * unit for v in chunk])
    return rows


def report_image(topic, msg):
    print("[Image] %s" % topic)
    print("  frame_id=%s  stamp=%.3f  size=%dx%d  encoding=%s  step=%d  data=%d 字节"
          % (msg.header.frame_id,
             msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
             msg.width, msg.height, msg.encoding, msg.step, len(msg.data)))
    rows = to_grid(msg)
    if rows is None:
        print("  （不是可解析的深度编码，跳过数值统计）")
        return None
    h, w = len(rows), len(rows[0])
    vals, nan, inf = [], 0, 0
    for row in rows:
        for v in row:
            if v != v:
                nan += 1
            elif v == float("inf") or v == float("-inf"):
                inf += 1
            else:
                vals.append(v)
    vals.sort()
    if not vals:
        print("  没有任何有限值（nan=%d inf=%d）" % (nan, inf))
        return rows
    print("  有限值 %d/%d   nan=%d  inf(无回波)=%d" % (len(vals), w * h, nan, inf))
    print("  min=%.4f  max=%.4f  mean=%.4f  p50=%.4f"
          % (vals[0], vals[-1], sum(vals) / len(vals), vals[len(vals) // 2]))
    print("  center(%d,%d)=%.4f" % (w // 2, h // 2, rows[h // 2][w // 2]))
    print("  3x3 采样（行=v，列=u）：")
    for v in (h // 4, h // 2, 3 * h // 4):
        print("    v%-3d  " % v + "  ".join(
            "u%-3d=%8.4f" % (u, rows[v][u]) for u in (w // 4, w // 2, 3 * w // 4)))
    return rows


def report_cloud(topic, msg, max_samples=20000):
    print("[PointCloud2] %s" % topic)
    print("  frame_id=%s  size=%dx%d  npoints=%d  point_step=%d  data=%d 字节"
          % (msg.header.frame_id, msg.width, msg.height,
             msg.width * msg.height, msg.point_step, len(msg.data)))
    print("  fields=" + "  ".join(
        "%s@%d/type%d×%d" % (f.name, f.offset, f.datatype, f.count) for f in msg.fields))
    off = {f.name: f.offset for f in msg.fields}
    if not all(k in off for k in ("x", "y", "z")):
        print("  缺 x/y/z，跳过")
        return
    data = bytes(msg.data)          # 同样必须转成真字节串
    n = msg.width * msg.height
    stride = max(1, n // max_samples)
    xs, ys, zs = [], [], []
    ps = msg.point_step
    for i in range(0, n, stride):
        base = i * ps
        for name, lst in (("x", xs), ("y", ys), ("z", zs)):
            o = base + off[name]
            lst.append(array.array("f", data[o:o + 4])[0])
    good = [(x, y, z) for x, y, z in zip(xs, ys, zs)
            if abs(x) < 1e6 and abs(z) < 1e6]
    print("  采样 %d 点，其中有限 %d" % (len(xs), len(good)))
    if not good:
        return
    for i, lst in enumerate((xs, ys, zs)):
        v = sorted(x for x in lst if abs(x) < 1e6)
        print("  %s: min=%.4f max=%.4f mean=%.4f"
              % ("xyz"[i], v[0], v[-1], sum(v) / len(v)))
    axis = min(good, key=lambda p: math.hypot(p[0], p[1]))
    print("  离光轴最近的点：x=%.4f y=%.4f z=%.4f（z 即该点深度）" % axis)


def report_info(topic, msg):
    print("[CameraInfo] %s" % topic)
    print("  frame_id=%s  size=%dx%d  distortion=%s"
          % (msg.header.frame_id, msg.width, msg.height, msg.distortion_model))
    if len(msg.k) >= 9 and any(msg.k):
        print("  K = [fx=%.4f  0  cx=%.4f | 0  fy=%.4f  cy=%.4f | 0 0 1]"
              % (msg.k[0], msg.k[2], msg.k[4], msg.k[5]))
    else:
        print("  K 全零")


def analyze(rows, truths, fx0, near, min_count, tol=0.01):
    h, w = len(rows), len(rows[0])
    colcnt = []
    for u in range(w):
        c = 0
        for r in range(h):
            d = rows[r][u]
            if 0.0 < d < near:
                c += 1
        colcnt.append(c)
    runs, cur = [], None
    for u in range(w):
        if colcnt[u] >= min_count:
            cur = [u, u] if cur is None else [cur[0], u]
        elif cur is not None:
            runs.append(tuple(cur))
            cur = None
    if cur is not None:
        runs.append(tuple(cur))

    print("\n=== 深度图里的近处物体（depth < %.2f m）===" % near)
    print("  共 %d 段（轮廓会把侧面一起算进来，比正面宽）" % len(runs))
    print("  段  u范围      轮廓宽 v范围    n      中位深度 均值深度  正面u范围    正面宽 正面深度")
    out = []
    for (u0, u1) in runs:
        ds, vmin, vmax, colmed = [], h, -1, {}
        for u in range(u0, u1 + 1):
            cs = []
            for r in range(h):
                d = rows[r][u]
                if 0.0 < d < near:
                    cs.append(d)
                    ds.append(d)
                    if r < vmin:
                        vmin = r
                    if r > vmax:
                        vmax = r
            if cs:
                cs.sort()
                colmed[u] = cs[len(cs) // 2]
        ds.sort()
        hist = {}
        for d in ds:
            k = round(d / 0.005)
            hist[k] = hist.get(k, 0) + 1
        d_mode = max(hist, key=hist.get) * 0.005
        flat = [u for u in sorted(colmed) if abs(colmed[u] - d_mode) <= tol]
        fu0, fu1 = (flat[0], flat[-1]) if flat else (u0, u1)
        rec = dict(u0=u0, u1=u1, wpx=u1 - u0 + 1, v0=vmin, v1=vmax, n=len(ds),
                   med=ds[len(ds) // 2], mean=sum(ds) / len(ds),
                   fu0=fu0, fu1=fu1, fwpx=fu1 - fu0 + 1, fd=d_mode)
        out.append(rec)
        print("  %-3d %4d-%-4d %5d  %4d-%-4d %6d %8.4f %8.4f  %4d-%-4d %6d %8.4f"
              % (len(out), u0, u1, rec["wpx"], vmin, vmax, rec["n"],
                 rec["med"], rec["mean"], fu0, fu1, rec["fwpx"], d_mode))

    if not out:
        print("  没找到 —— 标定块可能没生成，或相机没朝 +x")
        return

    cx, cy = w / 2.0, h / 2.0
    print("\n=== 标定块核对（基准 fx=%.4f, cx=%.1f）===" % (fx0, cx))
    print("  只用正面宽度：正面与光轴垂直、深度为常数 d，宽度严格等于 fx*w/d")
    print("  真值块 宽度  y真值  d(m)   预测u中心 实测u中心    Δu  预测宽 实测宽  Δ宽  fx实测  y反算")
    fx_all = []
    for name, wtrue, ytrue, xfront in truths:
        d = xfront - CAM_X
        u_pred = cx - fx0 * (ytrue / d)
        wpx_pred = fx0 * wtrue / d
        best = min(out, key=lambda r: abs((r["fu0"] + r["fu1"]) / 2.0 - u_pred))
        uc = (best["fu0"] + best["fu1"]) / 2.0
        fx_meas = best["fwpx"] * best["fd"] / wtrue
        y_impl = -(uc - cx) / fx0 * best["fd"]
        fx_all.append(fx_meas)
        print("  %-5s %.2f  %+.2f  %.2f  %8.1f %9.1f %+5.1f %6.1f %6d %+4d %7.1f  %+.3f"
              % (name, wtrue, ytrue, d, u_pred, uc, uc - u_pred,
                 wpx_pred, best["fwpx"], best["fwpx"] - wpx_pred, fx_meas, y_impl))
    if fx_all:
        m = sum(fx_all) / len(fx_all)
        print("\n  fx 实测均值 = %.1f px，相对基准 %+.1f%%" % (m, (m / fx0 - 1.0) * 100.0))
    print("\n  判读：Δu 三块一致偏同一方向 → cx 不在中心；")
    print("        三个 fx实测 一致偏大/偏小 → 基准 fx 错；")
    print("        y反算 与 y真值同号且接近 → 图像左右方向与光轴朝向都对；")
    print("        y反算 与 y真值符号相反 → 图像镜像，x 轴约定要改。")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calib", action="store_true",
                    help="[已不推荐] 数像素边缘估 fx。房间里能看到地板时，"
                         "地板会把整幅图连成一段，此功能会给出废数。"
                         "几何验证请用 tools/measure_pillars.py")
    ap.add_argument("--fx", type=float, default=554.256479,
                    help="基准 fx，默认 320/tan(30°)；有 camera_info 时可传真值")
    ap.add_argument("--near", type=float, default=2.0, help="视为近处物体的深度上限")
    ap.add_argument("--min-count", type=int, default=8, help="列内至少几个有效像素")
    args = ap.parse_args()

    rclpy.init()
    node = Node("camera_probe")
    print("等待相机话题出现（最多 20 s）……")
    t0 = time.time()
    found = {}
    while time.time() - t0 < 20.0:
        for name, types in node.get_topic_names_and_types():
            if "camera" in name and name not in found:
                found[name] = types[0]
        if found:
            break
        rclpy.spin_once(node, timeout_sec=0.2)
    if not found:
        print("没等到任何含 'camera' 的话题 —— 仿真没起，或传感器没实例化")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    print("找到 %d 个相机话题：\n" % len(found))
    for name in sorted(found):
        print("  %-34s %s" % (name, found[name]))
    print()

    depth_rows, depth_topic = None, None
    for name in sorted(found):
        t = found[name]
        if t.endswith("sensor_msgs/msg/Image"):
            msg = grab(node, name, Image)
            if msg is None:
                print("[Image] %s —— 8 s 内没收到消息\n" % name)
                continue
            rows = report_image(name, msg)
            print()
            if rows is not None and depth_rows is None:
                depth_rows, depth_topic = rows, name
        elif t.endswith("sensor_msgs/msg/PointCloud2"):
            msg = grab(node, name, PointCloud2)
            if msg is None:
                print("[PointCloud2] %s —— 8 s 内没收到消息\n" % name)
                continue
            report_cloud(name, msg)
            print()
        elif t.endswith("sensor_msgs/msg/CameraInfo"):
            msg = grab(node, name, CameraInfo)
            if msg is None:
                print("[CameraInfo] %s —— 8 s 内没收到消息\n" % name)
                continue
            report_info(name, msg)
            print()

    if args.calib:
        if depth_rows is None:
            print("没有可解析的深度图，跳过标定分析")
        else:
            print("标定分析基于 %s (%dx%d)"
                  % (depth_topic, len(depth_rows[0]), len(depth_rows)))
            print("注意：房间里能看到地板时，地板深度连续铺满每一列，会把整幅图")
            print("      连成一段导致柱子的正面宽度无法分离。几何验证请用")
            print("      tools/measure_pillars.py（它只取水平线以上，不受地板影响）。\n")
            analyze(depth_rows, TRUTHS, args.fx, args.near, args.min_count)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

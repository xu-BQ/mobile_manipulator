#!/usr/bin/env python3
"""把标定块在世界坐标系里量出来，跟真值逐项对账。

用法：
  python3 measure_pillars.py

它在验证四件事（一次全部验完）：
  1. camera_info 的 K 对不对   —— 像素 → 射线的映射
  2. 深度值是不是真米          —— 反投影出的 Z
  3. TF 链对不对               —— camera_optical_frame → base_footprint
  4. 三个轴的方向约定对不对    —— 量出来的 y/z 与真值是否同号同量级

【为什么不数像素边缘，而要量 3D 坐标】
  数边缘只能验 fx；量 3D 坐标同时验 K、深度尺度、TF 和轴向，而且误差直接是
  厘米口径 —— 正是抓取需要的那种精度说法。

【为什么只取上半幅图】
  相机水平安装、地面在相机下方 → 图像里 v < cy（水平线）以上永远看不到地板。
  只取上半幅，地板就不会把整幅图连成一片（上一版 --calib 就是被地板搞崩的）。

【为什么匹配真值时要同时看 u 和宽度】
  远墙也是一张竖直平面，它被柱子切成的几段宽度也在 8~200 px 之间。只按 u 中心
  配对会把"墙"错配成柱子，算出 1.3 m 的假误差。所以再加一条宽度一致性：
  实测宽必须落在 预测宽 ±max(10px, 35%) 之内。
"""
import argparse
import array
import math
import sys
import time

import rclpy
import tf2_ros
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

# 标定块前表面中心的世界坐标真值：(名字, x_front, y, z_center, 宽度)
# 机器人底座在世界原点（base_footprint 在 (0,0,0)），base_chassis 抬到 z=0.10
TRUTHS = [
    ("big",   1.60,  0.30, 0.30, 0.40),
    ("mid",   1.60, -0.15, 0.30, 0.20),
    ("small", 1.60, -0.60, 0.30, 0.10),
]

# 相机光心在 base_footprint 正前方 0.19 m（base_chassis 上 0.19 + 底盘中心）。
# 预测像素位置/宽度时必须用"相机到柱面的距离 = 前表面 x - 0.19"，不能用前表面 x。
CAM_X = 0.19

U_TOL = 45.0      # u 中心允许偏差（像素）
W_TOL = 0.35      # 宽度允许相对偏差


def grab(node, topic, mtype, timeout=10.0):
    slot = {}
    sub = node.create_subscription(
        mtype, topic, lambda m: slot.setdefault("m", m), qos_profile_sensor_data)
    t0 = time.time()
    while "m" not in slot and time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    return slot.get("m")


def to_grid(msg):
    data = bytes(msg.data)
    if msg.encoding != "32FC1" or msg.step != msg.width * 4:
        return None
    if len(data) != msg.step * msg.height:
        return None
    rows = []
    for r in range(msg.height):
        off = r * msg.step
        rows.append(list(array.array("f", data[off:off + msg.width * 4])))
    return rows


def column_medians(rows, band):
    """每一列在 [0, band) 行内有效深度的中位数。竖直平面 → 每列是常数。"""
    w = len(rows[0])
    med = [None] * w
    for u in range(w):
        vals = []
        for r in range(band):
            d = rows[r][u]
            if 0.0 < d < 1e6:
                vals.append(d)
        if len(vals) >= 5:
            vals.sort()
            med[u] = vals[len(vals) // 2]
    return med


def find_planes(med, tol, min_count, max_planes=6):
    """把每列的中位深度做直方图，峰值就是一张张竖直平面。"""
    hist = {}
    for d in med:
        if d is not None:
            k = round(d / 0.005)
            hist[k] = hist.get(k, 0) + 1
    peaks = []
    for k in sorted(hist, key=lambda x: -hist[x]):
        d = k * 0.005
        if hist[k] < min_count:
            continue
        if all(abs(d - p) > tol for p in peaks):
            peaks.append(d)
        if len(peaks) >= max_planes:
            break
    return sorted(peaks)


def group_runs(med, plane_d, tol):
    cols = [u for u in range(len(med))
            if med[u] is not None and abs(med[u] - plane_d) <= tol]
    runs, cur = [], None
    for u in cols:
        if cur is None or u - cur[1] > 1:
            if cur is not None:
                runs.append(tuple(cur))
            cur = [u, u]
        else:
            cur[1] = u
    if cur is not None:
        runs.append(tuple(cur))
    return runs


def quat_rotate(q, p):
    qv = (q.x, q.y, q.z)
    qw = q.w
    t = (2 * (qv[1] * p[2] - qv[2] * p[1]),
         2 * (qv[2] * p[0] - qv[0] * p[2]),
         2 * (qv[0] * p[1] - qv[1] * p[0]))
    cr = (qv[1] * t[2] - qv[2] * t[1],
          qv[2] * t[0] - qv[0] * t[2],
          qv[0] * t[1] - qv[1] * t[0])
    return tuple(p[i] + qw * t[i] + cr[i] for i in range(3))


def match_run(uc, wpx, cx, fx, truths):
    """按 u 中心 + 宽度一致性配对真值；两条都过才算匹配。"""
    best, bd = None, 1e9
    for name, xf, yt, zt, wt in truths:
        depth = xf - CAM_X
        u_pred = cx - fx * (yt / depth)
        w_pred = fx * wt / depth
        if abs(uc - u_pred) > U_TOL:
            continue
        if abs(wpx - w_pred) > max(10.0, W_TOL * w_pred):
            continue
        dd = abs(uc - u_pred)
        if dd < bd:
            best, bd = (name, xf, yt, zt, wt), dd
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--depth", default="/camera/depth_image")
    ap.add_argument("--info", default="/camera/camera_info")
    ap.add_argument("--frame", default="base_footprint", help="要换算到的目标坐标系")
    ap.add_argument("--tol", type=float, default=0.01, help="同一平面的深度容差")
    ap.add_argument("--min-count", type=int, default=10, help="平面最少几列")
    ap.add_argument("--max-run", type=int, default=200, help="超过这么多列的段视为墙/地板")
    args = ap.parse_args()

    rclpy.init()
    node = Node("measure_pillars")

    info = grab(node, args.info, CameraInfo)
    if info is None or not any(info.k):
        print("%s 没有可用的 K，无法反投影" % args.info)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    print("K: fx=%.4f fy=%.4f cx=%.4f cy=%.4f   frame_id=%s"
          % (fx, fy, cx, cy, info.header.frame_id))

    msg = grab(node, args.depth, Image)
    if msg is None:
        print("%s 没有消息" % args.depth)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)
    rows = to_grid(msg)
    if rows is None:
        print("深度图编码/长度不符合预期：%s step=%d" % (msg.encoding, msg.step))
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    h, w = len(rows), len(rows[0])
    band = int(cy)
    print("深度图 %dx%d，取 0..%d 行（水平线以上，地板不会出现）" % (w, h, band))

    med = column_medians(rows, band)
    planes = find_planes(med, args.tol, args.min_count)
    print("\n检测到的竖直平面（每列中位深度的峰值）：")
    for d in planes:
        n = sum(1 for m in med if m is not None and abs(m - d) <= args.tol)
        print("  深度 %7.4f m  占 %3d 列" % (d, n))

    tf_buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buffer, node)
    t0 = time.time()
    tf = None
    while time.time() - t0 < 8.0:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tf = tf_buffer.lookup_transform(args.frame, info.header.frame_id,
                                            rclpy.time.Time())
            break
        except Exception:
            pass
    if tf is None:
        print("\n拿不到 %s ← %s 的 TF。检查 robot_state_publisher 是否在跑、"
              "URDF 里 camera_optical_frame 是否还在" % (args.frame, info.header.frame_id))
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)
    tr, rot = tf.transform.translation, tf.transform.rotation
    yaw = math.atan2(2 * (rot.w * rot.z + rot.x * rot.y),
                     1 - 2 * (rot.y * rot.y + rot.z * rot.z))
    print("\nTF %s ← %s : t=(%.3f, %.3f, %.3f)  yaw=%.2f°"
          % (args.frame, info.header.frame_id, tr.x, tr.y, tr.z, math.degrees(yaw)))

    print("\n=== 反投影 + 对账 ===")
    print("  块    u范围     正面像素 宽(测/预)  u质心 v质心  深度   实测 xyz              真值 xyz             Δ(m)")
    errs = []
    for d in planes:
        for (u0, u1) in group_runs(med, d, args.tol):
            wpx = u1 - u0 + 1
            if wpx > args.max_run or wpx < 8:
                continue
            pts = []
            for u in range(u0, u1 + 1):
                # 注意：质心用【全幅】的行，不能用上半幅。
                # 柱子正面的深度是常数，地板深度随行连续变化，只在水平线附近
                # 有约 2 行落入同一容差 —— 对质心影响可忽略（<1 行）。
                # 若只用上半幅，竖直方向会被截断，v 质心被人为抬高，
                # 反投影出的 z 会系统性偏高约 8 cm。
                for r in range(h):
                    if abs(rows[r][u] - d) <= args.tol:
                        pts.append((r, u))
            if len(pts) < 200:
                continue
            uc = sum(p[1] for p in pts) / len(pts)
            vc = sum(p[0] for p in pts) / len(pts)
            p_opt = ((uc - cx) * d / fx, (vc - cy) * d / fy, d)
            p_rot = quat_rotate(rot, p_opt)
            p_out = (p_rot[0] + tr.x, p_rot[1] + tr.y, p_rot[2] + tr.z)

            m = match_run(uc, wpx, cx, fx, TRUTHS)
            if m is None:
                print("  %-4s %4d-%-4d %7d   %3d/-     %6.1f %5.1f %7.3f (%7.3f,%6.3f,%6.3f)   无匹配"
                      % ("?", u0, u1, len(pts), wpx, uc, vc, d, *p_out))
                continue
            name, xf, yt, zt, wt = m
            wpred = fx * wt / (xf - CAM_X)
            err = math.sqrt((p_out[0] - xf) ** 2 + (p_out[1] - yt) ** 2
                            + (p_out[2] - zt) ** 2)
            errs.append(err)
            print("  %-4s %4d-%-4d %7d  %3d/%-3.0f   %6.1f %5.1f %7.3f (%7.3f,%6.3f,%6.3f) (%6.3f,%6.3f,%6.3f) %5.3f"
                  % (name, u0, u1, len(pts), wpx, wpred, uc, vc, d,
                     *p_out, xf, yt, zt, err))

    if errs:
        print("\n  匹配到 %d 块，3D 距离误差：最大 %.3f m，平均 %.3f m"
              % (len(errs), max(errs), sum(errs) / len(errs)))
    print("\n  判读：误差 < 0.02 m → K、深度尺度、TF、轴向全部正确；")
    print("        若 y 或 z 系统性错号 → 某个固定关节的 rpy 约定反了；")
    print("        若 z 系统性偏大/偏小 → 相机安装高度记错（相机在 0.17 m）。")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

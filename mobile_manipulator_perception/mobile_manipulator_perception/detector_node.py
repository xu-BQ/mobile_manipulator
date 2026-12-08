#!/usr/bin/env python3
"""目标检测节点：RGB-D 图 → base_footprint 下的三维位置。

数据流：
    /camera/image       (rgb8)   ┐
    /camera/depth_image (32FC1) ├─ 近似时间同步
    /camera/camera_info (K)     ┘
        → HSV 阈值取 mask → 开/闭运算 → 取最大连通域
        → mask 内有效像素用 K 反投影成光学系点集
        → tf2 变换到 base_footprint
        → 取各轴中位数作目标位置
        → 发布 PoseStamped + Marker（RViz 里能看见）

四个设计取舍（都不是随手定的，改动前先想清楚代价）：

1) 用 ApproximateTimeSynchronizer，不用 ExactTimeSynchronizer。
   三路消息的时间戳都从 gz 桥接过来，不保证逐位相同；精确同步在这种链路上
   会永远不触发，表现为"节点起了但什么都不发"。

2) 不用 cv_bridge，自己按 encoding 解包。
   rgb8 的长度是 w*h*3、32FC1 是 w*h*4，都能当场校验。多一层 cv_bridge 就多
   一处可能悄悄改语义的地方 —— 0013 那个"字节当浮点"的错误就是这么来的。

3) 输出的是【可见表面质心】，不是【物体几何中心】。
   单视角只能看到正面，几何中心要靠"知道尺寸"或"对称性假设"。这个定义差异
   必须在验收时计入：对 0.10 m 的立方体，两者相差 0.05 m。把定义写进话题名
   （/perception/target_pose 的 position 就是表面质心）比让下游去猜要好。

4) 用中位数而不是均值。
   深度图在物体边缘有混合像素（一个像素里一半物体一半背景），飞点会拉偏均值，
   中位数对此不敏感。
"""
import math

import numpy as np
import cv2
import rclpy
import tf2_ros
from cv2 import connectedComponentsWithStats as _ccs
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker

# ---------------------------------------------------------------- 纯函数部分
# 这一层不依赖 ROS，可以用合成数据离线验证（见 tools/ 里的自测说明）。


def parse_rgb(msg):
    """rgb8 → (h, w, 3) uint8。编码/长度不符就返回 None，绝不猜。"""
    data = bytes(msg.data)
    if msg.encoding != "rgb8":
        return None
    if msg.step != msg.width * 3 or len(data) != msg.step * msg.height:
        return None
    arr = np.frombuffer(data, dtype=np.uint8).reshape(msg.height, msg.step)
    return arr[:, :msg.width * 3].reshape(msg.height, msg.width, 3)


def parse_depth(msg):
    """32FC1 → (h, w) float32，单位米。编码/长度不符就返回 None。"""
    data = bytes(msg.data)
    if msg.encoding != "32FC1":
        return None
    if msg.step != msg.width * 4 or len(data) != msg.step * msg.height:
        return None
    arr = np.frombuffer(data, dtype=np.float32).reshape(msg.height, msg.step // 4)
    return arr[:, :msg.width]


def segment(rgb, hsv_low, hsv_high, min_area):
    """颜色阈值 → 最大连通域的布尔 mask。找不到就返回 None。"""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    low = np.array(hsv_low, dtype=np.uint8)
    high = np.array(hsv_high, dtype=np.uint8)
    mask = cv2.inRange(hsv, low, high)
    k = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)   # 去掉孤立噪点
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)  # 补掉物体内部的小洞
    n, labels, stats, _ = _ccs(mask, connectivity=8)
    if n <= 1:
        return None
    areas = stats[1:, cv2.CC_STAT_AREA]
    idx = 1 + int(np.argmax(areas))
    if int(areas[idx - 1]) < int(min_area):
        return None
    return labels == idx


def backproject(mask, depth, fx, fy, cx, cy, max_range):
    """mask 内像素 → 光学系点集 (N,3)。深度无效/超量程的像素直接丢。"""
    vs, us = np.nonzero(mask)
    d = depth[vs, us].astype(np.float64)
    ok = np.isfinite(d) & (d > 0.05) & (d < max_range)
    if int(ok.sum()) < 30:
        return None
    z = d[ok]
    x = (us[ok] - cx) * z / fx
    y = (vs[ok] - cy) * z / fy
    return np.stack([x, y, z], axis=1)


def trim_by_depth(pts, tol):
    """只保留深度接近中位数的点。

    为什么必须有这一步：真实渲染会在物体边缘产生"飞点"——那圈像素的深度落在
    背景上（这里是 2.785 m），反投影出来是远方的点。它们占少数，不影响中位数，
    但会把 min/max 撑开，让尺寸算成 1.9 m。对一个垂直于光轴的平面，正表面的
    深度是常数，所以"只留中位深度附近"就是在物理上"只留正表面"，不是妥协。
    """
    if pts is None or len(pts) == 0:
        return None
    z = pts[:, 2]
    m = float(np.median(z))
    keep = np.abs(z - m) < tol
    if int(keep.sum()) < 30:
        return None
    return pts[keep]


def quat_to_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def apply_tf(pts, tf):
    """(N,3) 光学系 → 目标系。tf 是 target ← source。"""
    t = tf.transform.translation
    R = quat_to_mat(tf.transform.rotation)
    return pts @ R.T + np.array([t.x, t.y, t.z])


def pca_yaw(pts):
    """XY 平面主方向 → yaw。对立方体这种对称物体不可信（模 90°），
    只有长条/长方体才有意义。是为了让 Marker 有个朝向，不是位姿解算。"""
    xy = pts[:, :2] - pts[:, :2].mean(axis=0)
    cov = xy.T @ xy
    evals, evecs = np.linalg.eigh(cov)
    v = evecs[:, int(np.argmax(evals))]
    return math.atan2(float(v[1]), float(v[0]))


# ---------------------------------------------------------------- 节点部分


class TargetDetector(Node):
    def __init__(self):
        super().__init__("target_detector")

        self.declare_parameter("image_topic", "/camera/image")
        self.declare_parameter("depth_topic", "/camera/depth_image")
        self.declare_parameter("info_topic", "/camera/camera_info")
        self.declare_parameter("target_frame", "base_footprint")
        self.declare_parameter("pose_topic", "/perception/target_pose")
        self.declare_parameter("marker_topic", "/perception/target_marker")
        self.declare_parameter("hsv_low", [40, 80, 60])
        self.declare_parameter("hsv_high", [80, 255, 255])
        self.declare_parameter("min_area", 300)
        self.declare_parameter("max_range", 3.0)
        self.declare_parameter("depth_tol", 0.05)
        self.declare_parameter("sync_slop", 0.05)

        p = self.get_parameter
        self.target_frame = p("target_frame").value
        self.hsv_low = list(p("hsv_low").value)
        self.hsv_high = list(p("hsv_high").value)
        self.min_area = int(p("min_area").value)
        self.max_range = float(p("max_range").value)
        # 注意：p = self.get_parameter 是 __init__ 的局部别名，回调里用不到，
        # 所以凡是回调要用的参数都必须落到 self 上（这里就是 depth_tol）。
        self.depth_tol = float(p("depth_tol").value)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.pose_pub = self.create_publisher(
            PoseStamped, p("pose_topic").value, 10)
        self.marker_pub = self.create_publisher(
            Marker, p("marker_topic").value, 10)

        img_sub = Subscriber(self, Image, p("image_topic").value,
                             qos_profile=qos_profile_sensor_data)
        depth_sub = Subscriber(self, Image, p("depth_topic").value,
                               qos_profile=qos_profile_sensor_data)
        info_sub = Subscriber(self, CameraInfo, p("info_topic").value,
                              qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer(
            [img_sub, depth_sub, info_sub], 10, float(p("sync_slop").value))
        self.sync.registerCallback(self.on_frame)

        self.n_frames = 0
        self.n_hits = 0
        self.get_logger().info(
            "监听 %s + %s + %s；HSV %s~%s；目标系 %s"
            % (p("image_topic").value, p("depth_topic").value,
               p("info_topic").value, self.hsv_low, self.hsv_high,
               self.target_frame))

    # ------------------------------------------------------------ 回调

    def on_frame(self, img_msg, depth_msg, info_msg):
        self.n_frames += 1
        rgb = parse_rgb(img_msg)
        depth = parse_depth(depth_msg)
        if rgb is None or depth is None:
            self.get_logger().warn(
                "编码不符：image=%s depth=%s" % (img_msg.encoding, depth_msg.encoding),
                throttle_duration_sec=2.0)
            return
        if rgb.shape[:2] != depth.shape[:2]:
            self.get_logger().warn(
                "image %s 与 depth %s 尺寸不一致"
                % (rgb.shape[:2], depth.shape[:2]), throttle_duration_sec=2.0)
            return

        mask = segment(rgb, self.hsv_low, self.hsv_high, self.min_area)
        if mask is None:
            self.get_logger().info(
                "第 %d 帧：未找到目标（累计命中 %d）" % (self.n_frames, self.n_hits),
                throttle_duration_sec=3.0)
            return

        k = info_msg.k
        pts = backproject(mask, depth, k[0], k[4], k[2], k[5], self.max_range)
        if pts is None:
            self.get_logger().info("mask 内有效深度不足", throttle_duration_sec=2.0)
            return

        pts = trim_by_depth(pts, self.depth_tol)
        if pts is None:
            self.get_logger().info("过滤后剩余点太少", throttle_duration_sec=2.0)
            return

        tf = self.lookup(info_msg.header.frame_id, img_msg.header.stamp)
        if tf is None:
            return

        pts_t = apply_tf(pts, tf)
        center = np.median(pts_t, axis=0)
        # 尺寸用 min/max：trim_by_depth 已经把飞点清掉，此时 min/max 是无偏的；
        # 改用 5/95 分位反而会系统性缩水约 10%（均匀方块实测 0.087 vs 0.099）。
        size = pts_t.max(axis=0) - pts_t.min(axis=0)
        yaw = pca_yaw(pts_t)

        self.publish(img_msg.header.stamp, center, yaw, size, pts.shape[0])
        self.n_hits += 1
        self.get_logger().info(
            "目标 @ %s：xyz=(%.3f, %.3f, %.3f) 尺寸=(%.3f, %.3f, %.3f) yaw=%.1f° 点=%d"
            % (self.target_frame, center[0], center[1], center[2],
               size[0], size[1], size[2], math.degrees(yaw), pts.shape[0]),
            throttle_duration_sec=1.0)

    def lookup(self, source_frame, stamp):
        """先按图像时间戳查；查不到退回最新。静态 TF 两者等价。"""
        for t in (stamp, Time()):
            try:
                return self.tf_buffer.lookup_transform(
                    self.target_frame, source_frame, t, timeout=Duration(seconds=0.2))
            except tf2_ros.TransformException:
                continue
        self.get_logger().warn(
            "拿不到 %s ← %s 的 TF" % (self.target_frame, source_frame),
            throttle_duration_sec=2.0)
        return None

    def publish(self, stamp, center, yaw, size, npts):
        ps = PoseStamped()
        ps.header.stamp = stamp
        ps.header.frame_id = self.target_frame
        ps.pose.position.x = float(center[0])
        ps.pose.position.y = float(center[1])
        ps.pose.position.z = float(center[2])
        ps.pose.orientation.z = math.sin(yaw / 2.0)
        ps.pose.orientation.w = math.cos(yaw / 2.0)
        self.pose_pub.publish(ps)

        mk = Marker()
        mk.header = ps.header
        mk.ns = "target"
        mk.id = 0
        mk.type = Marker.CUBE
        mk.action = Marker.ADD
        mk.pose = ps.pose
        mk.scale.x = float(max(size[0], 0.01))
        mk.scale.y = float(max(size[1], 0.01))
        mk.scale.z = float(max(size[2], 0.01))
        mk.color.r = 0.1
        mk.color.g = 1.0
        mk.color.b = 0.2
        mk.color.a = 0.6
        mk.lifetime = Duration(seconds=0.5).to_msg()
        self.marker_pub.publish(mk)


def main():
    rclpy.init()
    node = TargetDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

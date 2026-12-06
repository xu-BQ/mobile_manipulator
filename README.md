# ROS2移动操作机器人项目开发

目标：Gazebo 中的移动操作机器人（差速底盘 + 六轴机械臂 + 深度相机）完整任务闭环：
SLAM 建图 → Nav2 导航至作业区 → 视觉检测并解算目标 3D 位姿 → MoveIt2 规划抓取 → 搬运放置。

## 设备用途
- 笔记本：Gazebo 仿真世界、MoveIt2、Nav2/SLAM、任务调度与容错；
- RDK X3：通过局域网 DDS 与笔记本互联，运行视觉感知节点（地平线 BPU 工具链量化部署
  YOLO 类检测模型），订阅仿真相机图像话题，发布检测结果；IMX219 用于"真实图像 vs
  仿真图像"检测对照演示；

## 当前处于阶段0
第 1 小步：核验笔记本 ROS2 基线
第 2 小步：建立双机网络分层基线
第 3 小步：核验 RDK 的 ROS2/DDS 基线
第 4 小步：RDK → 笔记本的跨机 DDS 通信
第 5 小步：笔记本 → RDK 的反向 DDS 通信
第 6 小步：初始化 Git 仓库与选型文档骨架
第 7 小步：盘点笔记本现有 Gazebo 环境
第 8 小步：完成官方配对调研并写入 ADR
第 9 小步：Fortress 安装前依赖变更审查
第 10 小步：安装 Fortress/ros_gz 并核验命令版本
第 11 小步：启动 Fortress 最小空世界
第 12 小步：验证 Fortress → ROS2 的 `/clock` 桥接
第 13 小步：核验六轴机械臂与 gz_ros2_control 候选
第 14 小步：安装 Fortress 控制接口并审查 UR 集成
第 15 小步：用官方示例验证 Fortress 机械臂控制
第 16 小步：核验深度相机接口
第 16 小步补验：真正启动 RGBD 并补齐相机参数
第 16 小步排查：验证本地深度相机世界
第 16 小步补验：补齐 CameraInfo 与点云
第 17 小步：完成 ADR 的阶段 0 选型证据
第 18 小步：MoveIt2 最小集成验证
第 18 小步补验：查清 MoveIt 实际运动学参数
第 19 小步：用 IK 服务验证 KDL 是否真的可用

## Environment Requirements:
OS: Ubuntu 22.04
ROS 2: Humble
Simulation: Gazebo Fortress (Ignition Gazebo 6, version 6.18.0)
Bridge: ros_gz (ros-humble-ros-gz)

## Gazebo 版本
本项目默认使用 ROS 2 Humble 与 **Gazebo Fortress (ignition-gazebo6)** 作为仿真环境。
请确保安装以下相关包：
sudo apt install ros-humble-ros-gz ros-humble-gz-ros2-control

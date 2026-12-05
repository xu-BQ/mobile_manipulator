# ADR-0001: Gazebo 版本与 ROS2 集成方案选型

- Status: Draft
- Date: 2026-12-5
- Decision: Pending

## Context 背景
固定平台： Ubuntu 22.04 + ROS2 Humble;
项目目标：六轴机械臂、深度相机、`ros2_control`、MoveIt2，后续还要扩展底盘;
当前本地现状：机器已有 Gazebo Classic（11.10.2） 环境;

## Requirements and Constraints 需求与限制
- 功能条件：
  1. 支持 `ros2_control`、MoveIt2、机械臂、深度相机传感器仿真
  2. 支持仿真时间同步（sim_time）、传感器数据桥接到 ROS 2
  3. 能够在 Ubuntu 22.04 + Humble 上通过官方源正常安装
  4. 模型、插件、URDF/SDF 可维护，方便后续增加移动底盘
- 支持周期约束：
  1. 尽量匹配项目维护周期，优先选用官方仍在维护的 LTS 版本
  2. 记录 EOL 时间，评估项目交付周期是否会跨 EOL
- 可回退性要求：
  1. 主方案验证失败时，能够切换到备选回退方案继续开发
  2. 回退方案的风险要明确记录，不长期依赖已停止维护版本

## Candidates 候选方案
- Gazebo Fortress + ros_gz（主候选，官方推荐配对）
Humble 官方推荐组合，LTS；使用 `ros-humble-ros-gz` 元包
配套 `gz_ros2_control`，适配现代 ros2_control、MoveIt2
- Gazebo Classic + gazebo_ros（回退候选）
本地已有环境，老插件、旧模型兼容性好；但已经 EOL
配套 `gazebo_ros`、`gazebo_ros2_control`，不再接收官方维护
- 其他非默认组合（Harmonic + Humble 等）：不纳入默认选型
属于 “可以跑但需谨慎” 的组合，需要额外添加源、源码编译，维护成本高，不作为标准候选。

## Verification Plan 验证计划
-启动空世界、加载模型、关节控制、相机输出；
-不扩展成完整阶段 1 方案。

## Experimental Evidence 实验数据
- 本地实测：
  - 当前已安装 `ros2_control`、`ros2_controllers` 等基础控制框架包；
  - 经 `apt-cache policy` 确认，`ros-humble-gz-ros2-control`（对应 Fortress 控制接口）在 APT 源中有候选版本，当前未安装，可安装；
  - UR 系列包（`ros-humble-ur-description`、`ros-humble-ur-simulation-gz` 等）在 APT 源中有候选版本，当前未安装，可安装；
  - xArm 系列包（`ros-humble-xarm-*`）在当前配置的 APT 源中无法定位，需考虑源码编译方案。
  - /usr/bin/gazebo、/usr/bin/gz 指向 Gazebo Classic 11.10.2；Classic 相关包存在。
  - `/usr/bin/gazebo`、`/usr/bin/gz` 指向 Gazebo Classic 11.10.2；Classic 相关包存在
- 官方资料：
  - Gazebo 兼容配对页面：https://gazebosim.org/docs/latest/ros_installation，查阅日期：2026‑12‑05
- Gazebo 发布周期页面：https://gazebosim.org/docs/fortress/releases/，查阅日期：2026‑12‑05
- Classic 公告：https://classic.gazebosim.org/blog/gazebo11，查阅日期：2026‑12‑05
- 关键时间：Fortress EOL：2026‑9；Gazebo Classic 11 EOL：2025‑01‑29，已停止维护.Humble支持截止时间2027-5

## Decision 决定
- 状态：`Pending`
- 策略：优先验证候选 **Fortress + ros_gz**；验证通过后作为主仿真环境；如果出现阻塞性兼容问题，临时回退到 Classic + gazebo_ros。
- 备注：回退方案仅作为临时应急手段，不建议长期交付使用。

## Consequences 后果

## Rollback Plan 回退方案
- 原则：保留本机已有的 Gazebo Classic 环境，不卸载 Classic 来制造回退条件。
- 触发条件：Fortress + ros_gz 在最小验证项上出现阻塞性问题，无法在合理时间内修复。
- 回退动作：切换到候选方案 Classic + gazebo_ros 继续开展验证与开发。
- 约束：Classic 仅作为临时兜底，不适合长期交付；后续条件允许时，仍需要重新评估 Fortress 主方案。

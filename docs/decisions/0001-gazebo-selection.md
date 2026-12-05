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
- **验证项**：Fortress 6.18.0 与 Classic 11.10.2 并存
  - **命令或入口**：`ign gazebo --version` / `gazebo --version`
  - **结果**：终端分别输出 6.18.0 与 11.10.2，双版本共存未发生冲突。
  - **限制**：两个版本的底层通信机制（Ignition Transport vs. Gazebo Transport）互相独立，不可混用插件。

- **验证项**：空世界及 Transport
  - **命令或入口**：`ign gazebo -r empty.sdf` / `ign topic -l`
  - **结果**：GUI 正常拉起，无致命报错，`ign topic` 能正常列出底层话题。
  - **限制**：GUI 渲染需占用一定显卡/内存资源。

- **验证项**：`/clock` 桥接
  - **命令或入口**：`ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock`
  - **结果**：桥接节点成功创建，`ros2 topic hz /clock` 可稳定接收到仿真时间。
  - **限制**：必须显式通过桥接节点转换，ROS 2 原生节点才能使用仿真时间（需设置 `use_sim_time: True`）。

- **验证项**：UR 官方 `ur_sim_control.launch.py`
  - **命令或入口**：`ros2 launch ur_simulation_gz ur_sim_control.launch.py`
  - **结果**：成功加载 UR 机械臂模型与 Fortress 仿真环境，无依赖报错。
  - **限制**：需确保系统已安装 `ros-humble-ur-simulation-gz` 和 `ros-humble-gz-ros2-control`。

- **验证项**：两个控制器 active
  - **命令或入口**：`ros2 control list_controllers`
  - **结果**：`joint_state_broadcaster` 和 `joint_trajectory_controller` 状态均显示为 `active`。
  - **限制**：控制器加载依赖正确的 `ros2_control` 硬件接口插件配置。

- **验证项**：`/joint_states` 约 500 Hz
  - **命令或入口**：`ros2 topic hz /joint_states`
  - **结果**：终端显示平均频率约为 500 Hz。
  - **限制**：频率受仿真步长和 CPU 性能影响，过高会占用较多计算资源。

- **验证项**：深度图 32FC1 约 20 Hz
  - **命令或入口**：`ros2 topic echo /depth_camera --once --field encoding` / `ros2 topic hz /depth_camera`
  - **结果**：encoding 输出为 `32FC1`，频率统计约为 20 Hz。
  - **限制**：由于 Fuel 下载失败，此处使用的是本地 `depth_camera_sensor.sdf` 世界文件，且话题名为 `/depth_camera`，需手动进行桥接验证。

- **验证项**：CameraInfo 和点云
  - **命令或入口**：`ign topic -l | grep -E 'camera_info|point'`
  - **结果**：Gazebo 原生端存在 `/camera_info` 和 `/depth_camera/points` 话题。
  - **限制**：在之前的纯深度图桥接命令中，并未将这些话题一并桥接到 ROS 2，且缺乏 RGB 图像，无法完成完整的 RGBD 目标位姿解算。

- **验证项**：RGBD Fuel 失败及本地资源缺失
  - **命令或入口**：`ros2 launch ros_gz_sim_demos rgbd_camera.launch.py`
  - **结果**：官方 Launch 尝试从 Fuel 下载 `rgbd_camera.sdf` 失败，导致 Gazebo Server 崩溃 (exit code 255)。
  - **限制**：国内网络环境无法直连 Gazebo Fuel 服务器；本地 `ros_gz_sim_demos` 包内仅包含 launch 文件，缺失默认的 sdf 世界文件。后续验证必须显式指定本地已有的 SDF 路径（如 `gz_args:="-r /usr/share/.../depth_camera_sensor.sdf"`）。
- 官方资料：
  - Gazebo 兼容配对页面：https://gazebosim.org/docs/latest/ros_installation，查阅日期：2026‑12‑05
- Gazebo 发布周期页面：https://gazebosim.org/docs/fortress/releases/，查阅日期：2026‑12‑05
- Classic 公告：https://classic.gazebosim.org/blog/gazebo11，查阅日期：2026‑12‑05
- 关键时间：Fortress EOL：2026‑9；Gazebo Classic 11 EOL：2025‑01‑29，已停止维护.Humble支持截止时间2027-5

## Decision 决定
**Status**: `Accepted for Stage 1` (注：仅代表通过阶段 0 调研，允许进入阶段 1，尚非全项目最终验收)
**决策内容与理由**：
1. **为什么目前选择 Fortress 作为主线，而不是立即回退 Classic？**
   - **官方长期支持**：Fortress 是 Gazebo 目前与 ROS 2 Humble 官方推荐的 LTS（长期支持）配对版本，而 Classic 已经 EOL（停止维护），继续依赖 Classic 存在安全和生态断供风险。
   - **链路已跑通**：在阶段 0 的实测中，Fortress 成功实现了空世界渲染、`/clock` 桥接、UR 机械臂仿真、双控制器激活（500Hz 状态反馈），以及深度相机话题（20Hz）的稳定桥接。核心感知与控制链路已被证实可用，没有必须回退的致命缺陷。
2. **RGBD 资源失败对项目有什么影响，准备在哪一步正面处理？**
   - **影响**：官方提供的 `rgbd_camera.launch.py` 默认依赖 Gazebo Fuel 从外网拉取 `rgbd_camera.sdf`。由于国内网络限制，该下载失败会导致 Gazebo Server 崩溃（exit 255），阻碍了开箱即用的 RGBD 测试。
   - **处理计划**：在**阶段 0** 已通过直接指定本地 `depth_camera_sensor.sdf` 的路径绕过了该问题，验证了纯深度图链路。在**阶段 1** 中，将正面处理此问题：即自行编写或修改本地的 `.sdf` 模型（整合 RGB 和深度），并在 launch 文件中显式配置 `ros_gz_bridge` 参数，彻底摆脱对 Fuel 网络的依赖。
3. **旧 `ign_ros2_control` 插件名弃用警告如何处理，是否现在修改 `/opt/ros`？**
   - **处理策略**：**绝对不修改 `/opt/ros` 下的系统文件**。直接修改系统目录会导致后续 `apt` 升级时发生包冲突或被覆盖。
   - **应对方案**：当前的弃用警告（Deprecated warning）不影响控制器加载和功能运行，暂时容忍。后续在编写我们自己的 URDF/Xacro 时，在 `<gazebo>` 标签中直接使用新的 `gz_ros2_control` 命名空间，或者通过项目工作空间（Workspace）的 Launch 文件进行重映射（Remap）来消除警告。
4. **保留 Classic 的目的和回退触发条件是什么？**
   - **目的**：作为兜底方案。防止在 Fortress 迁移过程中遇到不可逾越的深坑导致项目进度停滞；同时，部分旧的遗留代码或第三方插件可能仍强依赖 Classic 生态。
   - **回退触发条件**：若在阶段 1 及后续开发中，遇到以下情况且短期内无法解决：
     1. 机械臂核心控制插件在 Fortress 下存在严重 Bug 导致无法抓取。
     2. URDF 模型转换为 SDF 时出现严重的几何/物理失真。
     3. 关键传感器（如特定类型的激光雷达或相机）在 Fortress 下完全找不到替代插件。
   - **触发后动作**：立即切换至候选方案 `Classic + gazebo_ros` 继续开发，并重新评估该决策。

## Consequences 后果

## Rollback Plan 回退方案
- 原则：保留本机已有的 Gazebo Classic 环境，不卸载 Classic 来制造回退条件。
- 触发条件：Fortress + ros_gz 在最小验证项上出现阻塞性问题，无法在合理时间内修复。
- 回退动作：切换到候选方案 Classic + gazebo_ros 继续开展验证与开发。
- 约束：Classic 仅作为临时兜底，不适合长期交付；后续条件允许时，仍需要重新评估 Fortress 主方案。

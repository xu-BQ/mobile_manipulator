# 项目分层与阶段定位

- 日期：2026-12-07
- 用途：说明每个阶段在整体系统中的位置、交付了什么、边界在哪
- 当前进度：阶段 2 第 1 小步完成

## 1. 为什么按「不确定性来源」划分阶段

阶段不是按技术名词切的（不是「先学 URDF 再学 MoveIt」），而是按**每加一层会引入什么新的不确定因素**切的。
这样切的好处是：出了问题能定位到「哪一层新增的变量」；每阶段结束时都有一个可重复的对照实验作为验收。

| 阶段带来的新不确定性 | 处理方式 |
| --- | --- |
| 阶段 1：运动学与控制器语义 | 固定基座，只让机械臂动，没有底盘漂移干扰 |
| 阶段 2：累积误差与时间戳 | 先只做底盘，不加相机，避免传感器与 TF 混在一起 |
| 阶段 3：传感器坐标系与噪声 | 先只验证「点云落到哪个系」，不建图 |
| 阶段 4：地图与定位 | 先建图，再导航，分两步 |
| 阶段 5：视觉到几何的转换 | 先解算位姿，再抓取 |
| 阶段 6：跨机与集成 | 单机闭环稳定后再上 RDK X3 |

## 2. 七层结构

从物理到任务，本项目的完整栈：

```
L0 仿真与物理层   Gazebo Fortress：刚体、接触、摩擦、惯量、/clock
L1 硬件接口层     gz_ros2_control：joint state / command interface
L2 控制器层       joint_state_broadcaster、joint_trajectory_controller、diff_drive_controller
L3 状态与坐标层   TF 树、robot_state_publisher、odom
L4 运动规划层     MoveIt2（机械臂规划）、Nav2（底盘导航）
L5 感知层         深度相机、目标检测、3D 位姿解算
L6 任务与集成层   抓取-搬运-放置流程、跨机 DDS 部署
```

每层的职责与「缺了会怎样」：

| 层 | 解决什么问题 | 缺了会怎样 |
| --- | --- | --- |
| L0 | 让模型在物理世界里真实运动，提供统一的仿真时间 | 没有 `/clock`，所有 `use_sim_time` 节点时间戳错乱，TF 查不到 |
| L1 | 把 Gazebo 关节的读数与指令翻译成 ROS 2 的接口 | 控制器没有可读可写的接口，`list_controllers` 为空，任何控制都无从谈起 |
| L2 | 把「目标」变成「每个控制周期的关节指令」，并回读状态 | 只有模型没有执行器：给了目标也不会动，或动了但没人管到位误差 |
| L3 | 把「关节角度」换算成「世界里的位姿」，并提供里程计 | 任何跨坐标系的计算都失败；SLAM、Nav2、抓取全部失效 |
| L4 | 在约束下生成可行路径/轨迹 | 只能手写每个轨迹点，遇到障碍物与运动学约束就无解 |
| L5 | 把像素变成机器人能执行的三维目标 | 只能抓固定示教点，无法应对物体位置变化 |
| L6 | 把以上能力串成一条可重复的任务链 | 每层都能单独演示，但完不成一件实际的事 |

## 3. 各阶段与层的对应

| 阶段 | 覆盖的层 | 产物 | 状态 |
| --- | --- | --- | --- |
| 0 环境与选型 | L0 前置 | 双机 ROS 2 环境、Fortress 选型 ADR、跨机 DDS 验证 | 完成 |
| 1 固定基座机械臂 | L1–L4 的机械臂半边 | 三个执行层节点、`0003`–`0007` 文档 | 完成 |
| 2 移动底盘 | L1–L3 的底盘半边 | `mobile_manipulator_description`、`0008` | 进行中（第 1 小步完成） |
| 3 感知接入 | L5 的输入段 | 深度相机、静态 TF、点云坐标系 | 未开始 |
| 4 定位与导航 | L3 的 `map→odom` 段、L4 的 Nav2 | SLAM 地图、Nav2 导航 | 未开始 |
| 5 视觉抓取 | L5 的输出段 + L4 的 MoveIt | 检测 + 位姿解算 + 抓取 | 未开始 |
| 6 集成与跨机 | L6 | 端到端搬运、RDK X3 端侧部署 | 未开始 |

## 4. 当前 TF 链的实际形态

```
（阶段 4 才会有）map
        ↓
      odom            ← diff_drive_controller 发布（阶段 2）
        ↓
  base_footprint      ← 地面投影点
        ↓  fixed, z=0.10
    base_link         ← 底盘本体
        ├─ left_wheel_link   (continuous, y 轴)
        ├─ right_wheel_link  (continuous, y 轴)
        ├─ front_caster_link (continuous, 被动)
        └─ rear_caster_link  (continuous, 被动)
```

机械臂部分（阶段 1）暂时是独立的一条链，起点是 `world → base_link`，尚未挂到底盘上。
阶段 2 收尾时会把 `ur5e` 的基座固定到 `base_link` 上，两条链合并成一棵完整 TF 树。

## 5. 阶段 1 交付与结论摘要

**交付**：`mobile_manipulator_arm_control`（三个节点）+ `docs/architecture/0003`–`0007`。

**层次**：L1–L4 的机械臂半边。它证明了「目标 → 规划 → 执行 → 位姿核对」这条链在仿真里是通的。

**五条可复用的结论**（详见 `0007`）：

1. 缺 `/joint_states` 时，可动关节的 TF 是**不发布**，不是停在零位；
2. 控制器 `goal` 是到达容差，不是首点接受阈值；
3. `planning_time` 与 `executed 点数` 都有「分支未赋值」的假象；
4. 目标在碰撞中的返回码是 `-27 GOAL_STATE_INVALID`，`-12` 不在这条链路上；
5. `num_planning_attempts > 1` 会把所有失败掩码成 `99999`。

## 6. 阶段 2 第 1 小步交付与结论

**交付**：`mobile_manipulator_description`（xacro + 控制器配置 + launch）。

**层次**：L1–L3 的**底盘半边**。它补上了整条 TF 链最底下的 `odom → base_footprint`，这是后续 SLAM 与 Nav2 的前提。

**实测**：

| 项 | 值 |
| --- | --- |
| command 接口 | `left/right_wheel_joint/velocity` 均 `[available] [claimed]` |
| state 接口 | 4 关节 × (position, velocity) 共 8 条 |
| 控制器 | `joint_state_broadcaster`、`diff_drive_controller` 均 `active` |
| `/joint_states` | 100.0 Hz |
| odom 初值 | `x ≈ 1.5e-18`, `y ≈ 2.2e-15` |
| 0.2 m/s × 3 s 后 | `x = 0.680000000`, `y ≈ 3.7e-15`, yaw 不变 |
| TF | `odom → base_footprint` 的 `Translation [0.680, -0.000, 0.000]`，停车后 1 s 内不再增长 |

**0.68 m 的归因**：`0.68 / 0.2 = 3.4 s`，等于「发布 3.0 s + `cmd_vel_timeout` 0.5 s 内的尾巴约 0.4 s」。不是打滑；打滑的表现是 odom 继续增长而车不再移动。

**未验证项**：odom 与 Gazebo 世界里的真实位姿是否一致（缺少地面真值对照），留到阶段 4 用 `map → odom` 的漂移来量。

## 7. 设计取舍记录

1. **底盘走 `ros2_control`，不用 Gazebo 原生 diff_drive 插件**：让底盘与机械臂共用同一个 `/controller_manager` 与同一个 `update_rate`，避免出现两套栈、两套时间源。代价是 velocity 接口会让轮子瞬间加速，存在打滑风险（官方文档已说明），该风险由阶段 4 的地图漂移来度量。
2. **万向轮声明 state 接口但不声明 command 接口**：保持被动，同时让它们进入 `/joint_states`，这样 `robot_state_publisher` 才会发布它们的 TF，TF 树不会缺两条边（这是阶段 1 的教训）。
3. **`base_frame_id` 用 `base_footprint` 而不是 `base_link`**：Nav2 与 SLAM 都以地面投影为基准，`base_link` 离地 0.10 m 会让二维定位带一个固定高度偏置。

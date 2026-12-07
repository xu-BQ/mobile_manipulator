# 0010 阶段 2：把 UR5e 装到移动底盘上（单一模型 / 单一控制器 / 单一 TF 链）

本文记录阶段 2 第 3 小步的设计决策与实测。所有"预测"都是执行前写下的，实测后保留差异。

---

## 1. 目标与硬约束

把底盘、UR5e、深度相机合成**一个** Gazebo 模型，并且整机只有**一个** `/controller_manager`、**一条**连通的 TF 链。

三条硬约束决定了所有设计：

1. **必须是单一模型**。若底盘与臂是两个模型，底盘一动臂不跟着走，整机不是刚体，SLAM 与抓取全部失效。
2. **必须能复用阶段 1 的节点**。`fixed_arm_trajectory_client` / `moveit_plan_execute_client` / `pose_goal_client` 打的是 `/joint_trajectory_controller/follow_joint_trajectory`，且关节名是 `shoulder_pan_joint`…`wrist_3_joint`。
3. **必须保住第 2 小步的相机链路**（`/camera` 15 Hz）。

---

## 2. 四个决策

### 决策 1：底盘 link 改名 `base_link` → `base_chassis`

`ur_macro.xacro` 里的根关节是：

```xml
<joint name="base_joint" type="fixed">
  <xacro:insert_block name="origin"/>
  <parent link="${parent}"/>
  <child link="${tf_prefix}base_link"/>
</joint>
```

**UR 的宏自己会生成一个叫 `base_link` 的 link。** 我们底盘原来也叫 `base_link` → 重名，直接不可用。

两条路：

| 方案 | 代价 |
|---|---|
| 给 UR 加 `tf_prefix="arm_"` | 臂关节变成 `arm_shoulder_pan_joint` 等，阶段 1 三个节点 + MoveIt 配置全废 |
| 底盘改名 `base_chassis`（**采纳**） | TF 链多一层 `base_footprint → base_chassis → base_link`，臂关节名保持不变 |

采纳后代价只有一条 TF 边，收益是阶段 1 的全部代码零改动 —— 这是本步最关键的一笔交易。

### 决策 2：两个 `<ros2_control>` 块并存，不合并

- 臂的块由 `ur_ros2_control` 宏生成（`sim_ignition:=true` → `ign_ros2_control/IgnitionSystem`），关节限位与初始值都是 UR 官方给的
- 轮的块保持原样（`gz_ros2_control/GazeboSimSystem`）
- 两块挂同一个 `gz_ros2_control` 插件、同一个 `/controller_manager`

理由：两块**各自都被实测过**，风险只在"共存"；合并成一块需要手写 6 个关节的限位与初始值，反而引入新的不确定性。

**共存已被证明可行**：`ros2 control list_controllers` 三个控制器全部 `active`。

### 决策 3：臂的初始姿态用 UR 的 `initial_positions`

实测 `/joint_states` 首帧：`shoulder_lift = -1.57000`、`wrist_1 = -1.57000`，其余 `1e-8` 量级（数值零）。

→ UR 的 `initial_positions`（`shoulder_lift=-1.57, wrist_1=-1.57`）在 Gazebo 里**是生效的**，不需要额外设置初始位。

### 决策 4：底盘质量 5 kg → 40 kg

臂水平前伸时整机前翻。力矩平衡反解：

- UR5e 自重 18.4 kg，全展时臂质心约在底盘系 `x ≈ +0.47 m`
- 支撑多边形：轮在 `x=0`、万向轮在 `x=±0.17` → 前翻临界线 `x = +0.17`
- 不翻条件：`18.4 × 0.47 / (m + 18.4) < 0.17` → `m > 32.5 kg`
- 取 **40 kg**，余量约 13%

---

## 3. 实测数据

| 项目 | 实测值 |
|---|---|
| `list_controllers` | `joint_state_broadcaster` / `diff_drive_controller` / `joint_trajectory_controller` 均 **active** |
| `/joint_states` 关节数 | **10**（6 臂 + 2 轮 + 2 万向轮） |
| 臂初始位 | `shoulder_lift = -1.57000`、`wrist_1 = -1.57000`，其余 ≈0 |
| `tf2_echo base_footprint base_link_inertia` | `Translation [-0.050, 0.000, 0.150]`，`RPY [0, 0, 3.142]` |
| 质量 5 kg 时发全零目标 | **ABORTED，error_code = -4**（path tolerance violation），`tool0 = [0.776, 0.233, 0.543]` |
| 质量 40 kg 时发全零目标 | **SUCCEEDED，error_code = 0**，`tool0 = [0.767, 0.233, 0.213]` |
| 全零姿态下的 `tool0` | `Translation [0.767, 0.233, 0.213]`，`RPY [90.000, -0.000, 180.000]` |
| 臂伸出后底盘位移 | `/diff_drive_controller/odom`：`x = -6.6e-10`、`y = 6.1e-22` |
| `/camera` 回归 | **15.14 Hz** |

---

## 4. 三条被实测推翻的结论

### ① "`base_link_inertia` 被转 180°，臂装反了" —— 错

TF 里 `base_footprint → base_link_inertia` 的 `RPY = [0, 0, 3.142]`，看着像装反。但把臂伸到全零位后，`tool0` 的 `x = +0.767` —— **在相机同一侧，物理朝向是对的**。

那 180° 是 UR 自己的 frame 约定（`base_link` 按 REP-103 对齐 X+ 朝前，`base_link_inertia` 内部 X+ 朝后），不是机械装反。**判朝向只能看末端实际位置，不能看 frame 的 RPY。**

### ② "UR5e 左右对称，全零位末端 y 应≈0" —— 错

预测 `[0.83, 0.00, 0.31]`，实测 `[0.767, 0.233, 0.213]`。**y 差了 23 cm。**

UR5e 的关节链自带横向偏置（肩/肘/腕在 y 方向各有 0.1 量级偏移），`base_link_inertia` 的 180° 翻转不会抵消它们，反而同向叠加。

结论：**末端位姿不能按"对称臂"手算，必须用 `compute_fk` 或 `tf2_echo` 实测。** 这条直接决定了阶段 4 —— 3D 位姿解算必须走 MoveIt FK，不能用自己手推的运动学。

### ③ "5 kg 底盘够用" —— 错

力矩算下来质心 `x ≈ 0.37 m`，超出支撑边界 `0.17 m` **两倍多**，不是"勉强"，是"必然翻"。实测也确实是翻倒后才报的 path tolerance violation（error_code -4）。

---

## 5. 复现命令

```bash
colcon build --packages-select mobile_manipulator_description --symlink-install
source install/setup.bash
ros2 launch mobile_manipulator_description base_gazebo.launch.py
```

```bash
ros2 control list_controllers                     # 3 个 active
timeout 6 ros2 run tf2_ros tf2_echo base_footprint base_link_inertia
timeout 6 ros2 run tf2_ros tf2_echo base_footprint tool0
```
发全零目标（验证稳定与前伸）：
```bash
ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_1_joint, wrist_2_joint, wrist_3_joint], points: [{positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 4}}]}}"
```

---

## 6. 未做 / 待验证

- **MoveIt 尚未接入整机**：阶段 1 用的是 `ur_simulation_gz` 自带的 MoveIt 配置，其 `world` 里没有底盘；整机版 MoveIt（SRDF + 运动学 + 碰撞体 + `map` 之外的规划场景）还没做
- **臂在 home 姿态长时间是否下垂**：只看了首帧与动作后一帧，没有做 30 s 保持实验
- **阶段 1 客户端未在整机上跑**：其目标位姿按"臂基座在原点"设计，本机臂基座离地仅 0.15 m，有点位可能插地，需先接 MoveIt 用带避障的规划驱动
- **`odom` 与 Gazebo 真值对照**：仍无地面真值，计划用阶段 4 的 `map→odom` 漂移来量
- **`worlds/base_world.sdf` 的物理步长**：沿用 stock `1 ms`，未做步长对接触稳定性的对照
- `test/` 三个脚手架测试仍未替换，`colcon test` 从未执行

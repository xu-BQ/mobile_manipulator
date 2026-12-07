# 阶段 1 第 7 小步：tool0 位姿目标与障碍物验证

- 日期：2026-12-07
- 环境：Ubuntu 22.04.5 / ROS 2 Humble / Gazebo Fortress / `ur_simulation_gz` + `ur_moveit_config`
- 包：`mobile_manipulator_arm_control` 0.2.0
- 节点：`pose_goal_client`
- 前置：第 6 小步 `moveit_plan_execute_client`（关节空间目标）已通过

## 1. 本步目标

第 6 小步给的是**六关节数值**，MoveIt 只要落进 ±0.01 rad 的容差盒就算成功。
真实抓取不会这么下指令：上层视觉给出的是**末端位姿**（位置 + 姿态），关节值由 IK 反解。
本步要验证两件事：

1. 能否用「末端位姿 + 容差」作为目标，让 MoveIt 自己解 IK、规划、执行，并独立核对执行后的实际位姿；
2. 在规划场景里放一个障碍物后，同一个目标是否被真正挡住——即碰撞检查是否真的接入了规划。

## 2. 设计

### 2.1 用 FK 造目标，不用笛卡尔偏移

随手写一个 `x += 0.1` 的偏移可能根本不可达，失败时 `NO_IK_SOLUTION` 会和规划失败混在一起，无法归因。

本节点的做法是：取当前六关节值，只给 `target_joint` 加 `delta_rad`，得到一个**必然可达**的关节向量；再调 `/compute_fk` 把它换算成 `tool0` 在 `base_link` 下的位姿，用这个位姿当目标。
由构造保证「至少存在一个 IK 解」，于是失败只可能来自规划、碰撞或约束。

这不是逃避 IK——规划器仍然要自己解一次 IK，而且实测解出的关节值与 FK 种子完全不同（见 3.2），证明 IK 确实在工作。

### 2.2 约束构造

- `PositionConstraint`：`link_name=tool0`，`header.frame_id=base_link`，`BoundingVolume` 是边长 `2 * position_tolerance` 的 `BOX`，中心在目标位置；
- `OrientationConstraint`：目标四元数，三轴容差各 `orientation_tolerance`，`weight=1.0`；
- 组 `ur_manipulator`，速度/加速度缩放 0.2，`pipeline_id` 与 `planner_id` 传空串走默认管线（第 6 小步已证明默认管线名是 `move_group`，不是 `ompl`）。

### 2.3 障碍物进场景

`/apply_planning_scene`（`moveit_msgs/srv/ApplyPlanningScene`）发一个 `is_diff = true` 的 `PlanningScene`，里面放一个 `CollisionObject`：

- `obstacle=add`：`operation=ADD`，`BOX` 边长 `obstacle_size`（默认 0.10 m），位姿中心**就是目标位姿点**；
- `obstacle=remove`：`operation=REMOVE`，同一个 `id`（默认 `stage1_goal_box`）；
- `obstacle=none`：不发请求。

把方块放在目标中心，是为了让「目标构型本身就在碰撞中」——这是最干净的碰撞验证，不依赖路径是否恰好穿过障碍。

## 3. 实测一：位姿目标（无障碍）

起点关节（第 6 小步实验 D 的终态）：

```
[-0.007799, -1.175721, +0.002118, -1.568355, +0.007846, +0.001742]
```

求位姿用的关节向量把 `shoulder_lift` 由 `-1.175721` 改为 `-0.975721`（+0.2 rad），FK 返回：

```
tool0 in base_link: pos=(+0.5162, +0.2289, +0.9215)  rpy=(-1.5654, +0.6013, +0.0017)
```

### 3.1 规划（plan_only）

| 字段 | 值 |
| --- | --- |
| `error_code` | `1 (SUCCESS)` |
| `planning_time` | `5.000167 s` |
| planned 轨迹点数 | 12 |
| planned 轨迹时长 | `1.054073 s` |

`planning_time` 正好吃满 `allowed_planning_time = 5.0`。这是 OMPL 在「找到解」与「时间用尽」之间的边界情况，说明该位姿约束附近的可行区域较窄，RRTConnect 花了接近整个预算才连出一条路径。

### 3.2 规划 + 执行

| 字段 | 值 |
| --- | --- |
| `error_code` | `1 (SUCCESS)` |
| planned 轨迹点数 | 13 |
| planned 轨迹时长 | `1.159365 s` |
| 执行后位姿 | `pos=(+0.5081, +0.2261, +0.9172)  rpy=(-1.5432, +0.6249, +0.0548)` |
| 位置误差 | `9.555819e-03 m` |
| 姿态误差 | `5.007565e-02 rad`（2.869°） |
| 执行后关节 | `[-0.013088, -1.066059, +0.237556, -1.904387, +0.056356, +0.216942]` |

执行后关节与 FK 种子相差很大（`elbow` 从 `+0.002118` 到 `+0.237556`，`wrist_1` 从 `-1.568355` 到 `-1.904387`，`wrist_3` 从 `+0.001742` 到 `+0.216942`）。
这是「IK 真的解了」的直接证据：如果客户端只是把关节值原样送去执行，末端位姿会精确等于目标，而不会出现 9.6 mm / 2.9° 的残差。

残差的来源有两部分：规划器的目标只需落在 ±10 mm / ±0.05 rad 的容差盒内（不是精确点位），以及控制器跟踪误差。

## 4. 实测二：障碍物 add / remove 对照

### 4.1 执行轮（`num_planning_attempts = 5`，节点默认值，本轮尚未修正）

起点关节：

```
[-0.013088, -1.066059, +0.237556, -1.904387, +0.056356, +0.216942]
```

FK 目标：`pos=(+0.6400, +0.2243, +0.8018)  rpy=(-1.5233, +0.8243, +0.0680)`

| 运行 | `obstacle` | `error_code` | 点数 | `planning_time` | 结果 |
| --- | --- | --- | --- | --- | --- |
| A | `add` | `99999 FAILURE` | 0 | `0.000000 s` | 未执行 |
| B | `remove` | `1 SUCCESS` | 10 | `0.000000 s` | 执行成功 |

运行 B 执行后：`pos=(+0.6400, +0.2172, +0.7953)`，位置误差 `1.250959e-02 m`，姿态误差 `2.947442e-02 rad`（1.689°），终态关节 `[-0.023974, -0.961995, +0.426916, -1.943964, +0.091372, +0.172169]`。

### 4.2 归因轮（`plan_only = true`，臂不动，三次同起点同目标）

因为 `plan_only` 不产生运动，三次运行的起点与目标完全一致，只有「尝试次数」和「有无障碍」两个变量：

```
起点：[-0.023974, -0.961995, +0.426916, -1.943964, +0.091372, +0.172169]
目标：pos=(+0.7530, +0.2145, +0.6566)  rpy=(-1.4361, +1.0286, +0.1511)
```

| 运行 | `obstacle` | `num_planning_attempts` | `error_code` | 点数 | 实测耗时 |
| --- | --- | --- | --- | --- | --- |
| C | `add` | 1 | `-27 GOAL_STATE_INVALID` | 0 | `2.707 s` |
| D | `add` | 5 | `99999 FAILURE` | 0 | `2.715 s` |
| E | `remove` | 1 | `1 SUCCESS` | 18（`planning_time 0.109426 s`，时长 `1.686143 s`） | `1.781 s` |

C 与 D 的实测耗时几乎相同（2.707 / 2.715 s），说明规划器做了同样的工作；差别只在返回码。

## 5. 关键结论

### 5.1 目标落在碰撞中，MoveIt 返回的是 `-27`，不是 `-12`

最初预测 `-12 GOAL_IN_COLLISION`，实测为 `-27 GOAL_STATE_INVALID`。

`-27` 来自 OMPL 的 `PlannerStatus::INVALID_GOAL`，经 `logPlannerStatus()` 映射：

```cpp
case ompl::base::PlannerStatus::INVALID_GOAL:
  RCLCPP_WARN(LOGGER, "Invalid goal state");
  result = moveit_msgs::msg::MoveItErrorCodes::GOAL_STATE_INVALID;
  break;
```

语义是「目标区域的采样全部非法」：约束采样器在目标盒里采不到任何不与方块碰撞的构型，于是整个目标表示不可用。
`GOAL_IN_COLLISION(-12)` 在 Humble 的 OMPL 路径里并没有被这条链路使用——预测作废，以实测为准。

### 5.2 `99999` 是 `num_planning_attempts` 造成的码掩码

`ModelBasedPlanningContext::solve(timeout, count)` 的分叉：

```cpp
moveit_msgs::msg::MoveItErrorCodes result;
result.val = moveit_msgs::msg::MoveItErrorCodes::FAILURE;   // 99999
if (count <= 1 || multi_query_planning_enabled_) {
  std::ignore = ompl_simple_setup_->solve(ptc);
  result.val = logPlannerStatus(ompl_simple_setup_);        // 只有这条路径翻译成具体码
} else {
  if (ompl_parallel_plan_.solve(...) == ompl::base::PlannerStatus::EXACT_SOLUTION)
    result.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
  // 失败：什么都不写，result 保持 99999
}
```

`num_planning_attempts > 1` 时走并行分支，失败时既不翻译状态码，也不打印对应的 `WARN`。
C 与 D 就是这个对照：同一失败，`count=1` 得到 `-27`，`count=5` 得到 `99999`。

**因此客户端的 `num_planning_attempts` 默认值已改为 1**，避免以后所有规划失败都被压平成 `FAILURE`。

### 5.3 容差是「逐轴方盒」，判据不能用欧氏距离

`PositionConstraint` 的 `BoundingVolume` 是边长 `2 * tolerance` 的 `BOX`，在 `base_link` 的三个轴上各自放宽 ±10 mm。
允许的极限不是半径 10 mm 的球，而是半边长 10 mm 的立方体，**对角距离最大 √3 × 10 mm ≈ 17.3 mm**。

执行轮的 12.5 mm 与 10.7 mm 都是欧氏距离；拆成逐轴后：

```
dx = +9.197404e-03 m
dy = -2.049790e-03 m
dz = -5.077297e-03 m
欧氏 = 1.070387e-02 m
```

三轴各自都在 ±10 mm 内，判定为合格。文档与代码里一律以**逐轴**为准，欧氏距离只作参考。

### 5.4 同一请求两次规划，点数差 6 倍：RRTConnect 随机且非最优

`plan_only` 轮（E）得到 18 点 / `1.686143 s`；同样的起点、目标、容差、参数，执行轮得到 **108 点 / `10.602356 s`**。

两次请求完全一致，差别来自 OMPL 的随机采样：RRTConnect 找到第一条解就返回，不优化路径长度。
执行轮的解把 `wrist_3` 从 `+0.172169` 送到 `-6.094704`，摆幅 `6.266873 rad`（约 359.1°）。
在 `max_velocity_scaling_factor = 0.2`（UR5e 上限 π rad/s → 0.628 rad/s）下，仅这一关节就需要 ≥ 9.98 s，实测 10.60 s，与点数无关，与摆幅吻合。

这条现象必须记住：**「规划成功」不等于「动作合理」**。后续真抓取时，需要按「总关节行程最短」在多个 IK 解里挑一个，或者对 `wrist_3` 加邻近约束，避免末端绕腕近一整圈。
另外 `-6.094704` 距离 UR5e 的 `min_position = -2π`（`-6.283185`）只剩 0.19 rad，再远一点就会被限位卡住。

## 6. 未确认与风险

1. `2.707 s` 的实际耗时里包含节点启动与等待 `/joint_states` 的开销（对照 E 的 `1.781 s` 中规划仅 `0.109 s`），因此「规划器实际跑了多久」**未单独测量**，不能写成 2.0 s 预算吃满。
2. 失败时 `planning_time` 字段也不回填（读数为 `0.000000`），执行分支同样不回填；该字段只在 `plan_only` 且成功时可读。本节点已在日志里显式标注这一点。
3. 第 5.4 条的 IK 多解选择目前**未做优化**，属已知行为，留到抓取阶段处理。
4. `/apply_planning_scene` 服务存在且返回 `success`，但「方块确实进入了 MoveIt 的碰撞世界」是靠 add/remove 的行为对照间接证明的，未用 `/get_planning_scene` 直接读回世界里的对象列表。

## 7. 复现命令

```bash
# 位姿目标（无遮挡）：plan_only 与执行
ros2 run mobile_manipulator_arm_control pose_goal_client --ros-args -p plan_only:=true
ros2 run mobile_manipulator_arm_control pose_goal_client

# 目标处放 10 cm 方块，再规划同一目标
ros2 run mobile_manipulator_arm_control pose_goal_client --ros-args \
  -p obstacle:=add -p plan_only:=true -p num_planning_attempts:=1 -p allowed_planning_time:=2.0

# 移除方块，恢复可规划
ros2 run mobile_manipulator_arm_control pose_goal_client --ros-args \
  -p obstacle:=remove -p plan_only:=true -p num_planning_attempts:=1
```

## 8. 参考

- `model_based_planning_context.cpp`（`solve` 分支、`logPlannerStatus` 映射）：
  https://moveit.picknik.ai/humble/api/html/model__based__planning__context_8cpp_source.html
- `planning_pipeline.cpp`（`generatePlan` 与 `isPathValid` 复核）：
  https://moveit.picknik.ai/humble/api/html/planning__pipeline_8cpp_source.html
- `MoveItErrorCodes` 枚举值定义（`-27 GOAL_STATE_INVALID`、`99999 FAILURE`）：`moveit_msgs/msg/MoveItErrorCodes`

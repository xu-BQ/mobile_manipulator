# mobile_manipulator_arm_control

阶段 1：固定基座 UR5e 仿真的执行层功能包。三个节点，覆盖「自己构造轨迹」→「MoveIt 关节空间规划」→「MoveIt 位姿目标 + 障碍物」三层。

| 节点 | 作用 | 目标空间 |
| --- | --- | --- |
| `fixed_arm_trajectory_client` | 自己构造 `FollowJointTrajectory` 轨迹点，直发 JTC | 关节（单关节微位移） |
| `moveit_plan_execute_client` | 只给六关节约束，路径由 `move_group` 规划 | 关节（六维容差盒） |
| `pose_goal_client` | 给 `tool0` 的位置 + 姿态约束，由 MoveIt 解 IK | 笛卡尔位姿 |

## 前置条件

- ROS 2 Humble
- 已能通过 `ur_simulation_gz` 启动 Gazebo + `joint_trajectory_controller`
- 后两个节点需要 `ur_moveit_config` 提供的 `/move_action`

## 构建

```bash
cd ~/mobile_manipulator_ws
colcon build --packages-select mobile_manipulator_arm_control --symlink-install
source install/setup.bash
```

## 启动仿真

另开一个终端：

```bash
ros2 launch ur_simulation_gz ur_sim_control.launch.py
```

确认控制器已激活：

```bash
ros2 control list_controllers
```

应看到 `joint_state_broadcaster` 和 `joint_trajectory_controller` 均为 `active`。

需要 MoveIt 时改用：

```bash
ros2 launch ur_simulation_gz ur_sim_moveit.launch.py
```

## 节点 1：`fixed_arm_trajectory_client`

```bash
ros2 run mobile_manipulator_arm_control fixed_arm_trajectory_client
```

默认行为：读取当前六关节位置，只给 `shoulder_lift_joint` 增加 `0.2 rad`，
`time_from_start` 为 `3 s`。

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `delta_rad` | `0.2` | 目标关节相对当前位置的增量 |
| `duration_sec` | `3.0` | 轨迹时长，写入 `time_from_start` |
| `target_joint` | `shoulder_lift_joint` | 只允许受控六关节之一 |
| `max_abs_target_rad` | `2π` | 客户端侧目标绝对位置上界自检 |
| `joint_states_timeout_sec` | `10.0` | 等待首帧 `/joint_states` 的超时 |
| `server_timeout_sec` | `10.0` | 等待 Action Server 的超时 |
| `feedback_print_period_sec` | `0.5` | 反馈打印的最小时间间隔 |

```bash
ros2 run mobile_manipulator_arm_control fixed_arm_trajectory_client \
  --ros-args -p delta_rad:=0.2 -p duration_sec:=3.0
```

退出码：

| 退出码 | 含义 |
|---:|---|
| 0 | Goal 执行成功且 `error_code == 0` |
| 2 | `target_joint` 不在受控六关节中 |
| 3 | 等待 `/joint_states` 超时 |
| 4 | 目标超出客户端侧上界自检 |
| 5 | Action Server 不可用 |
| 6 | 发送 Goal 失败 |
| 7 | Goal 被拒绝（REJECTED） |
| 8 | 获取 Goal 结果失败 |
| 9 | Goal 未成功（非 SUCCEEDED 或 `error_code != 0`） |
| 130 | 用户 Ctrl-C |

## 节点 2：`moveit_plan_execute_client`

```bash
ros2 run mobile_manipulator_arm_control moveit_plan_execute_client
```

给六关节各一个 `JointConstraint`（±`joint_tolerance`），发 `/move_action`，
由默认规划管线出路径，`moveit_simple_controller_manager` 下发执行。

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `group_name` | `ur_manipulator` | 规划组 |
| `target_joint` | `shoulder_lift_joint` | 只改这一个关节 |
| `delta_rad` | `0.2` | 相对当前位置的增量 |
| `joint_tolerance` | `0.01` | 每个 `JointConstraint` 的上下容差（rad） |
| `max_velocity_scaling_factor` | `0.2` | 速度缩放 |
| `max_acceleration_scaling_factor` | `0.2` | 加速度缩放 |
| `allowed_planning_time` | `5.0` | 单次规划时间预算（s） |
| `num_planning_attempts` | `1` | **不要大于 1**，原因见下 |
| `plan_only` | `False` | 只规划不执行 |
| `pipeline_id` | 空 | 空 = 走默认管线 |
| `planner_id` | 空 | 同上 |
| `settle_sec` | `0.5` | 结果返回后静置读终态的时间 |
| `joint_states_timeout_sec` | `10.0` | 等待 `/joint_states` 的超时 |
| `server_timeout_sec` | `10.0` | 等待 `/move_action` 的超时 |

**两个容易踩的坑**：

1. `pipeline_id` 不要写 `"ompl"`。本机 `default_planning_pipeline` 是 `move_group`，
   写 `ompl` 会让 `resolvePlanningPipeline()` 返回空指针，`plan_only` 得到
   `99999`、规划+执行得到 `0`（字段默认值，非法码）。留空即可。
2. `num_planning_attempts` 不要大于 1。MoveIt 在 `count > 1` 时走 OMPL 的并行多次
   尝试分支，该分支失败时**不调用 `logPlannerStatus()`**，错误码停留在初始化的
   `99999 FAILURE`，真正的 `GOAL_STATE_INVALID` / `TIMED_OUT` / `PLANNING_FAILED`
   全部被吃掉，`move_group` 侧也不会打印对应的 WARN。

退出码：`0` 成功、`2` 非法关节名、`3` `/joint_states` 超时、`4` Action Server
超时、`5` 发送失败、`6` 被拒绝、`7` 取结果失败、`8` 未返回 SUCCESS、`130` Ctrl-C。

## 节点 3：`pose_goal_client`

```bash
ros2 run mobile_manipulator_arm_control pose_goal_client
```

目标不是手写的笛卡尔偏移，而是「当前关节 + `delta_rad`」经 `/compute_fk` 换算出的
`tool0` 位姿，由构造保证至少存在一个 IK 解。约束为：

- `PositionConstraint`：`tool0` 在 `base_link` 中，边长 `2 * position_tolerance` 的立方体；
- `OrientationConstraint`：目标四元数，三轴各 `orientation_tolerance`。

执行后用 tf2 独立读回 `tool0` 的实际位姿，与目标位姿比对。

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `group_name` | `ur_manipulator` | 规划组 |
| `target_joint` | `shoulder_lift_joint` | 用于生成目标位姿的关节 |
| `delta_rad` | `0.2` | 相对当前位置的增量 |
| `position_tolerance` | `0.01` | 位置容差（m），**逐轴** |
| `orientation_tolerance` | `0.05` | 姿态容差（rad），逐轴 |
| `max_velocity_scaling_factor` | `0.2` | 速度缩放 |
| `max_acceleration_scaling_factor` | `0.2` | 加速度缩放 |
| `allowed_planning_time` | `5.0` | 规划时间预算（s） |
| `num_planning_attempts` | `1` | 同节点 2，不要大于 1 |
| `plan_only` | `False` | 只规划不执行 |
| `pipeline_id` / `planner_id` | 空 | 走默认管线 |
| `base_frame` | `base_link` | 位姿参考系 |
| `tip_link` | `tool0` | 被约束的末端 link |
| `obstacle` | `none` | `none` / `add` / `remove` |
| `obstacle_id` | `stage1_goal_box` | 障碍物 id，add 与 remove 必须一致 |
| `obstacle_size` | `0.10` | 立方体边长（m），中心放在目标位姿点 |
| `joint_states_timeout_sec` | `10.0` | 等待 `/joint_states` 的超时 |
| `server_timeout_sec` | `10.0` | 等待 `/move_action` 的超时 |
| `fk_timeout_sec` | `5.0` | 等待 `/compute_fk` 的超时 |
| `scene_timeout_sec` | `5.0` | 等待 `/apply_planning_scene` 的超时 |
| `settle_sec` | `1.0` | 结果返回后静置读实际位姿的时间 |

**障碍物验证（单变量对照）**：

```bash
# 目标处放一个 10 cm 方块，再规划同一目标
ros2 run mobile_manipulator_arm_control pose_goal_client --ros-args \
  -p obstacle:=add -p plan_only:=true -p allowed_planning_time:=2.0

# 移除同一 id 的方块
ros2 run mobile_manipulator_arm_control pose_goal_client --ros-args \
  -p obstacle:=remove -p plan_only:=true
```

**读数的三个口径**：

1. **容差是方盒不是球**：位置容差逐轴各 ±10 mm，允许的极限是对角
   `√3 × 10 mm ≈ 17.3 mm`。判断是否合格看 `dx/dy/dz` 三轴，不要看欧氏距离。
2. **目标被挡住时返回 `-27 GOAL_STATE_INVALID`**，不是 `-12 GOAL_IN_COLLISION`。
   原因是目标区域的约束采样全都落在障碍物里，OMPL 报 `INVALID_GOAL`。
3. **`planning_time` 只在 `plan_only` 且成功时可读**。执行分支不回填该字段，
   失败时同样不回填，读到 `0.000000` 不代表规划耗时为 0。

退出码：`0` 成功、`2` 非法 `target_joint`、`3` `/joint_states` 超时、`5` FK 失败、
`6` Action Server 超时、`7` 发送失败或被拒绝、`8` 取结果失败、`9` 未返回 SUCCESS、
`10` `/apply_planning_scene` 不可用或返回失败、`11` 非法 `obstacle` 取值、`130` Ctrl-C。

## 代码边界

本包只负责「构造目标 + 发请求 + 核对结果」：

- 不实现运动学算法，IK/FK 全部交给 MoveIt 的 `/compute_ik`、`/compute_fk`；
- 不实现规划器，路径全部来自 `move_group`；
- 不直接给控制器发轨迹（除节点 1 的显式验证用途）。

目标值一律来自实时 `/joint_states`，避免用过期状态构造空操作轨迹。

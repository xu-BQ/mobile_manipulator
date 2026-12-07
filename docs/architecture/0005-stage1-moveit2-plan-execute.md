# 阶段 1 第 6 小步：MoveIt2 规划与执行

本文件记录第 6 小步的交付物与实测证据：把执行层从"手写关节轨迹点"升级为
"给目标约束，由 move_group 规划并下发执行"。同时记录一次真实的配置排障——
规划管线名写错导致的失败，以及由此得到的判读方法。

## 1. 本步在链条中的位置

阶段 1 的执行链自上而下是：MoveIt2 规划管线 → MoveGroup Action →
moveit_simple_controller_manager → joint_trajectory_controller →
gz_ros2_control 硬件接口 → Gazebo。本步只新增最上面一层，下面各层沿用第 3~5 小步
已验证的链路，不重复验证。

## 2. 交付物与节点设计

新增节点 `moveit_plan_execute_client`（与 `fixed_arm_trajectory_client` 同包，版本 0.2.0，
新增依赖 `moveit_msgs`）。

参数：

| 参数 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `group_name` | `ur_manipulator` | 规划组名 |
| `target_joint` | `shoulder_lift_joint` | 只允许受控六关节之一 |
| `delta_rad` | `0.2` | 目标关节相对当前位置的增量 |
| `joint_tolerance` | `0.01` | 每个关节目标的上下容差（构造 JointConstraint 用） |
| `max_velocity_scaling_factor` | `0.2` | 速度缩放 |
| `max_acceleration_scaling_factor` | `0.2` | 加速度缩放 |
| `allowed_planning_time` | `5.0` | 单次规划时间上限（s） |
| `num_planning_attempts` | `5` | 规划尝试次数 |
| `plan_only` | `false` | 只规划不执行 |
| `pipeline_id` | 空 | 空 = 使用 move_group 默认管线 |
| `planner_id` | 空 | 空 = 使用管线默认规划器 |

Goal 构造：`MotionPlanRequest` 填 `group_name`、`num_planning_attempts`、
`allowed_planning_time`、两个缩放系数、`pipeline_id`、`planner_id`，并把六个关节各写成
一条 `JointConstraint`（`position` 为目标值，`tolerance_above/below` 为
`joint_tolerance`，`weight=1.0`）；`PlanningOptions` 设 `plan_only`、`look_around=false`、
`replan=false`。目标值仍来自实时 `/joint_states` 首帧，只给 `target_joint` 叠加增量。

退出码：0 成功（含 `plan_only` 规划成功）；2 目标关节非法；3 等 `/joint_states` 超时；
4 等 Action Server 超时；5 发送失败；6 Goal 被拒；7 取结果失败；8 未返回 SUCCESS。

## 3. 本机接口盘点（实测）

- 节点：`/move_group`、`/move_group_private_*`、`/moveit_simple_controller_manager`、
  `/servo_node`、`/ros_gz_bridge`、`/rviz2_moveit`、`/controller_manager`、`/gz_ros2_control`
- 动作：`/move_action [moveit_msgs/action/MoveGroup]`、
  `/execute_trajectory [moveit_msgs/action/ExecuteTrajectory]`、
  `/joint_trajectory_controller/follow_joint_trajectory`、
  `/scaled_joint_trajectory_controller/follow_joint_trajectory`
- 服务：`/compute_ik`、`/compute_fk`、`/plan_kinematic_path`、`/compute_cartesian_path`
- 控制器：`joint_state_broadcaster`、`joint_trajectory_controller` 均为 `active`；
  `scaled_joint_trajectory_controller` 未出现在 `list_controllers`
- `MoveGroup` 动作字段：goal = `MotionPlanRequest request` + `PlanningOptions planning_options`；
  result = `error_code` + `trajectory_start` + `planned_trajectory` + `executed_trajectory` +
  `planning_time`；feedback = `string state`
- `ur_moveit_config/config/controllers.yaml` 的 `controller_names` 为
  `[scaled_joint_trajectory_controller, joint_trajectory_controller]`，第一个在本机未加载

## 4. 失败记录：pipeline_id 写成 ompl 导致规划请求被退回

初始实现把 `request.pipeline_id` 硬编码为 `"ompl"`。两次运行的返回码不同：

| 运行方式 | error_code | planning_time | planned 点数 | state 迁移 |
| :--- | ---: | ---: | ---: | :--- |
| `plan_only:=true` | `99999 (FAILURE)` | 0.000000 | 0 | PLANNING → IDLE |
| 默认（规划+执行） | `0`（非合法错误码，字段默认值） | 0.000000 | 0 | PLANNING → IDLE |

两个不同的值恰好是源码分叉的指纹（`move_action_capability.cpp`）：

- `plan_only` 分支走 `executeMoveCallbackPlanOnly`，`resolvePlanningPipeline` 返回空指针时
  直接 `res.error_code_.val = FAILURE` 并 `return`，客户端看到 99999；
- 规划+执行分支走 `planUsingPlanningPipeline`，同一处 `return solved` 的早退路径
  **跳过了后面的 `plan.error_code_ = res.error_code_`**，`plan.error_code_` 保持默认 0，
  客户端看到 0。

环境证据（`ros2 param get /move_group`）：

- `default_planning_pipeline` = `move_group`
- `ompl.planning_plugin` → `Parameter not set`
- `move_group.planning_plugin` = `ompl_interface/OMPLPlanner`
- `move_group.request_adapters` = `AddTimeOptimalParameterization`、
  `FixWorkspaceBounds`、`FixStartStateBounds`、`FixStartStateCollision`、
  `FixStartStatePathConstraints`
- `move_group.planner_configs.*` 存在

结论：这套 launch 把规划管线命名成了 `move_group`，不存在名为 `ompl` 的管线。
修正方式：把 `pipeline_id`、`planner_id` 参数化，默认空字符串，走默认管线。

## 5. 实验与数据

| 实验 | pipeline_id | plan_only | joint_tolerance | error_code | planning_time | 点数 | 轨迹时长 | 终态最大偏差 |
| :--- | :--- | :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| A | 空（默认） | true | 0.01 | 1 | 0.013435 | 10 | 0.895156 | 未执行 |
| B | `move_group` | true | 0.01 | 1 | 0.015047 | 11 | 0.907675 | 未执行 |
| C | 空 | false | 0.01 | 1 | 字段未填 | 10 | 0.883314 | 8.700332e-03（wrist_2） |
| D | 空 | false | 0.001 | 1 | 字段未填 | 10 | 0.892676 | 9.9132e-04（elbow） |

实验 B 的作用是确认"管线名确实是 `move_group`"：显式传这个名字也能规划成功。
实验 D 的初态取自实验 C 的终态（中间无其它 goal），因此可作连续对照。

终态六关节（节点按 6 位小数打印）：

- C：`[-0.007797, -1.374939, +0.001127, -1.569069, +0.008700, +0.001547]`
- D：`[-0.007799, -1.175721, +0.002118, -1.568355, +0.007846, +0.001742]`

实验 D 中 `shoulder_lift` 位移：目标 `-1.174939 - (-1.374939) = +0.2`，实际
`-1.175721 - (-1.374939) = +0.199218`，偏差 7.82e-4 rad。

## 6. 容差盒规律

MoveIt 的关节目标不是"点"，是每个关节 `position ± joint_tolerance` 构成的六维盒子，
规划器只需落在盒内。实测：

| `joint_tolerance` | 终态最大偏差 | 占容差比例 |
| ---: | ---: | ---: |
| 0.01 | 8.700332e-03 | 87.0% |
| 0.001 | 9.9132e-04 | 99.1% |

偏差随容差线性收紧，且两次都贴近上界。由此得到两条可写进设计的结论：

1. 终态偏差的主因是**目标容差**，不是控制器跟踪误差；
2. 若设计要求"非目标关节几乎不动"，必须把非目标关节的容差单独收紧（例如 1e-3 甚至更小），
   不能六个关节共用 ±0.01——实验 C 中 pan 动了 -7.8e-3、wrist_2 动了 +8.7e-3 就是代价。

补充量级核对：0.2 rad / 0.883 s ≈ 0.226 rad/s，在 `velocity_scaling=0.2` 下
（UR5e 关节速度上限 π rad/s，即 0.628 rad/s）留出加减速段后属合理区间，
说明 `AddTimeOptimalParameterization` 确实在按缩放系数做时间参数化。

## 7. 三个"看起来是故障、其实不是"的字段

| 现象 | 依据 | 结论 |
| :--- | :--- | :--- |
| 规划+执行分支 `planning_time: 0.000000` | `executeMoveCallbackPlanAndExecute` 全程未给 `action_res->planning_time` 赋值，只有 `plan_only` 分支写 | 字段未填，不代表耗时为 0；真实耗时看实验 A/B |
| `executed 轨迹点数: 0` 但臂确实动了 | `executed_trajectory` 仅在 `plan.executed_trajectory_` 非空时填充 | 不能拿 `executed_trajectory` 算执行精度；执行是否发生以 `/joint_states` 终态为准（本条机制**待核实**） |
| `move_group state` 没有 `MONITOR` | `startMoveExecutionCallback` 调 `setMoveState(MONITOR, nullptr)`，源码 `if (goal) publish_feedback` | 执行阶段按设计不发反馈，只能看到 PLANNING 与 IDLE |

## 8. 未验证项与结论边界

本轮**已实测**：MoveGroup 动作可调用；默认管线（名为 `move_group`）规划成功；显式
`pipeline_id:=move_group` 同样成功；规划+执行可让 `shoulder_lift` 移动约 0.2 rad；
终态偏差随目标容差线性变化。

本轮**未实测**，不得表述为已验证：

- 末端位姿目标（需要 IK 的路径）未测；
- 规划场景中没有障碍物，碰撞检查是否真正生效未验证（当前只有地面与臂自身）；
- 规划成功率与重复性未统计（每种参数只跑了一次）；
- 执行时 `moveit_simple_controller_manager` 实际选中哪个控制器未从日志逐字确认
  （`scaled_joint_trajectory_controller` 未 active，据此推断为 `joint_trajectory_controller`）；
- 执行精度只能用 `/joint_states` 终态评估，`executed_trajectory` 为空；
- 比 0.001 更紧的容差是否仍能规划成功未测；
- `colcon test` 未执行；`servo_node` 仍未接入。

## 9. 下一步

第 7 小步：位姿目标。给 `tool0` 一个六维目标（位置 + 姿态），走 IK + OMPL 规划并执行；
同时在规划场景里放一个障碍物，验证"规划器确实会避开碰撞"，而不是只在无障碍场景里跑通。

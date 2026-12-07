# 阶段 1 复盘：固定基座 UR5e 机械臂执行链路

- 日期：2026-12-07
- 范围：阶段 1 全部七小步（TF 树 → JTC 直发 → Action 客户端 → MoveIt 关节空间 → MoveIt 位姿 + 避障）
- 环境：Ubuntu 22.04.5 / ROS 2 Humble / Gazebo Fortress 6.18.0 / `gz_ros2_control` 0.7.21 / `ur_simulation_gz` / `ur_moveit_config`

## 1. 阶段目标与边界

本阶段只解决**机械臂本身**：固定基座、六自由度、不含底盘、不含视觉。
这样切开的原因是：底盘会引入里程计漂移、TF 时间戳、SLAM 回环三类噪声，而机械臂侧只会引入运动学与控制器语义。

先把「给定目标 → 关节运动 → 末端到达」这条链路做到可测量，后面每加一层新东西，才有可信的对照基线。
若一开始就把底盘 + 相机 + 机械臂全接上，出问题时无法判断是哪一层的错。

## 2. 系统组成（实际运行的数据流）

```
Gazebo Fortress (ign gazebo)
  └─ gz_ros2_control (System 插件，运行时注册 /gz_ros2_control 节点)
       └─ /controller_manager（由该插件内部创建）
            ├─ joint_state_broadcaster      → /joint_states (~500 Hz)
            └─ joint_trajectory_controller  → /joint_trajectory_controller/follow_joint_trajectory

robot_state_publisher  ← /joint_states
  └─ /tf (动态六关节) + /tf_static (fixed: base_link↔base_link_inertia, flange↔tool0)

move_group（来自 ur_simulation_gz 的 ur_sim_moveit.launch.py）
  ├─ 规划：OMPL（规划管线名 = move_group，插件 ompl_interface/OMPLPlanner）
  ├─ IK/FK：/compute_ik、/compute_fk
  └─ 执行：moveit_simple_controller_manager → joint_trajectory_controller

本包三个客户端
  fixed_arm_trajectory_client  → 直发 JTC（跳过 MoveIt）
  moveit_plan_execute_client   → /move_action（关节约束）
  pose_goal_client             → /move_action（位姿约束）+ /compute_fk + /apply_planning_scene
```

关键因果：`/joint_states` 一旦缺失，**可动关节的 TF 根本不发布**，不是「停在零位」。所以任何位姿核对都必须先确认 `/joint_states` 有数据。

## 3. 七小步一览

| 小步 | 目标 | 关键接口 | 实测结论 |
| --- | --- | --- | --- |
| 1 | TF 树与关节链 | `/tf`、`/tf_static`、`tf2_echo` | 六关节顺序 `shoulder_pan/lift → elbow → wrist_1/2/3`；`world→base_link` 由 `ur.urdf.xacro` 的 `base_joint` 给出 |
| 2 | 接口设计与文档化 | `/controller_manager`、`/move_action` | `gz_ros2_control` 是 System 插件，运行时注册节点；MoveIt 复用官方 `ur_moveit_config` |
| 3 | 首次关节轨迹（C++/CLI） | `FollowJointTrajectory` | 目标 `shoulder_lift -1.37`，`error_code 0`、`SUCCEEDED`；TF 交叉验证 `Translation [0.183, 0.233, 1.061]`、`RPY [-1.571, 0.202, -0.000]` |
| 4 | 控制器语义与容差 | `ur_controllers.yaml`、`joint_limits.yaml` | `goal: 0.1` 是**到达容差**；`trajectory: 0.2` 是路径容差；限位 ±2π、速度 π rad/s；非法关节名在客户端侧 `Goal was rejected` |
| 5 | Python Action 客户端 | `rclpy` Action + 反馈 | `error/v ≈ 0.02 s` 恒定偏移；6 s 位移偏差 `1.32e-12`；非目标关节变化 ≤2e-12 |
| 6 | MoveIt 关节空间规划执行 | `/move_action` | `pipeline_id="ompl"` 是错的（本机管线名 `move_group`）；容差 ±0.01 rad 时实际偏差可达 `8.7e-3`（87%） |
| 7 | MoveIt 位姿目标 + 避障 | `/compute_fk`、`/apply_planning_scene` | 目标在碰撞中返回 `-27`（不是 `-12`）；同一请求两次规划 18 点 vs 108 点 |

## 4. 被实测推翻或订正的六条结论

这一节是本阶段最有价值的部分：每一条都先有一个「看起来对」的推断，被数据否掉，再用源码解释。

### 4.1 缺 `/joint_states` 时，TF 是「不发布」而不是「停零位」

早期推断是「没有关节状态，TF 就停在零位」。实测发现可动关节的 TF **根本不出现**：`robot_state_publisher` 只对收到的关节值发 TF，缺失就跳过。
后果：任何「用 TF 反查末端位姿」的核对，若 `/joint_states` 没起来，会直接查不到变换，而不是查到一个零位假象。

### 4.2 控制器里的 `goal` 是到达容差，不是「首点接受阈值」

曾推断 `constraints.goal: 0.1` 是「轨迹第一个点的接受阈值」，据此解释「目标变化大就被拒」。
实测 `+1.0 rad` 的探针轨迹 `ACCEPTED → SUCCEEDED`，证伪该说法；`goal` 的真实含义是**终态到位容差**。拒收的真实原因是关节名不在控制器受控列表里。

### 4.3 `planning_time: 0` 与 `executed 轨迹点数: 0` 是两个不同源的假象

- `planning_time` 只有 `plan_only` 分支会赋值，规划+执行分支从不回填，读到 `0.000000` 与耗时无关；
- `executed_trajectory` 只在内部 `plan.executed_trajectory_` 非空时才填，执行成功也可能为 0 点。

两者都容易让人误判为「规划瞬间完成」「执行没发生」。

### 4.4 执行阶段不发 `MONITOR` 状态是按设计，不是异常

反馈只看到 `PLANNING → IDLE`，一度以为执行阶段丢了状态。源码里 `startMoveExecutionCallback` 的 `setMoveState(MONITOR, nullptr)` 传入了空 goal，`publish_feedback` 被 `if (goal)` 挡住，**执行期本来就不推 MONITOR**。

### 4.5 目标落在碰撞中的返回码是 `-27`，不是 `-12`

预测 `-12 GOAL_IN_COLLISION`，实测 `-27 GOAL_STATE_INVALID`。
原因：目标区域的约束采样全部非法，OMPL 报 `PlannerStatus::INVALID_GOAL`，经 `logPlannerStatus()` 映射为 `-27`；`-12` 在这条链路上没被使用。

### 4.6 `99999` 是参数造成的错误码掩码

`num_planning_attempts > 1` 时进入 OMPL 的并行多次尝试分支，失败既不调用 `logPlannerStatus()` 也不打印 WARN，错误码停在初始化的 `FAILURE(99999)`。
对照实验：同一失败，`count=1` 得 `-27`，`count=5` 得 `99999`，两次实测耗时 2.707 s / 2.715 s 几乎相同。
因此两个客户端的 `num_planning_attempts` 默认值均已改为 1。

## 5. 失败模式速查

| 症状 | 根因 | 定位手段 |
| --- | --- | --- |
| `error_code: 0` + 0 点 + state 只有 PLANNING→IDLE | `pipeline_id` 解析失败（执行分支漏赋 `error_code_`） | `ros2 param get /move_group default_planning_pipeline` |
| `plan_only` 得 `99999`，执行得 `0` | 同上，同一处源码分叉的两个出口 | 对比两次的返回码 |
| `99999` 且 `num_planning_attempts > 1` | 并行分支掩码，真实码被吞 | 传 `-p num_planning_attempts:=1` |
| `-27 GOAL_STATE_INVALID` | 目标区域采样全碰撞 | 用 `/apply_planning_scene` 移除同 id 障碍物再规划 |
| `-6 TIMED_OUT` | 预算内未找到可行路径 | 放宽 `allowed_planning_time` 或容差 |
| `-31 NO_IK_SOLUTION` | 位姿不可达 | 换位姿或放宽容差 |
| 客户端 `Goal was rejected`，服务端 `Incoming joint ... doesn't match` | 关节名不在控制器受控列表 | 用 `control_msgs` 的六个标准名 |
| `planning_time: 0.000000` | 分支未赋值，非真实耗时 | 用 `time` 量实际墙钟 |
| `executed 轨迹点数: 0` 但臂确实动了 | 字段条件填充 | 以 `/joint_states` 终值为准 |

## 6. IK 多解与「规划成功 ≠ 动作合理」

第 7 小步的位姿目标存在多组 IK 解。同一请求两次运行：

- `plan_only`：18 点，`1.686143 s`
- 规划 + 执行：**108 点，`10.602356 s`**

执行轮把 `wrist_3` 从 `+0.172169` 送到 `-6.094704`，摆幅 `6.266873 rad`（约 359.1°）。
在 0.2 速度缩放（上限 π rad/s → 0.628 rad/s）下，仅此关节就需 ≥ 9.98 s，与实测 10.60 s 吻合。

结论：RRTConnect 返回**第一条**可行解，不优化路径长度；点数多不等于路径复杂，时长由最大关节摆幅决定。
另外 `-6.094704` 距 `min_position = -2π` 仅剩 0.19 rad，再远就会被限位截断。

后续抓取阶段必须处理这一点：按「总关节行程最短」在多解中挑一个，或对 `wrist_3` 加邻近约束。

## 7. 容差语义的统一口径

| 层 | 参数 | 位置 | 值 | 含义 |
| --- | --- | --- | --- | --- |
| 控制器 | `constraints.goal` | `/opt/ros/humble/share/ur_simulation_gz/config/ur_controllers.yaml` | `0.1` | 终态到达容差（rad） |
| 控制器 | `constraints.trajectory` | 同上 | `0.2` | 路径跟踪容差（rad） |
| 控制器 | `goal_time` | 同上 | `0.0` | 允许超时（s） |
| 关节限位 | `max_position` | `ur_description/config/ur5e/joint_limits.yaml` | `±360°` | 位置硬限位 |
| 关节限位 | `max_velocity` | 同上 | `180°/s` | 速度硬限位 |
| MoveIt 关节目标 | `tolerance_above/below` | 客户端参数 | `0.01` | 每个关节的容差盒（rad） |
| MoveIt 位姿目标 | `position_tolerance` | 客户端参数 | `0.01` | **逐轴** ±10 mm 的立方体，对角 17.3 mm |
| MoveIt 位姿目标 | `orientation_tolerance` | 客户端参数 | `0.05` | 三轴各 ±0.05 rad |

判断是否合格一律**逐轴**比对，欧氏距离只作参考（第 7 小步实测：三轴均 ≤10 mm，欧氏 10.7 mm）。

## 8. 遗留问题与风险

1. `test/` 三个脚手架测试（`test_copyright`、`test_flake8`、`test_pep257`）仍是 `ament_python` 模板，`colcon test` 从未执行，对现有代码会报 lint 错，待替换。
2. `scaled_joint_trajectory_controller` 未出现在 `list_controllers`，但其 `follow_joint_trajectory` action 出现在 action 列表；`ur_moveit_config/config/controllers.yaml` 的 `controller_names` 含它。执行阶段实际选中哪个控制器**未从日志逐字确认**，仅按「未 active」推断为 `joint_trajectory_controller`。
3. `/apply_planning_scene` 是否让方块真的进入碰撞世界，是靠 add/remove 的行为对照间接证明，未用 `/get_planning_scene` 直接读回对象列表。
4. 跨机 DDS（笔记本 ↔ 地平线 RDK X3）仅验证过 `std_msgs/msg/String` 小消息；图像、点云、`/joint_states`、TF 跨机均未验证。
5. 深度相机为本地 `depth_camera_sensor.sdf`，纯深度无 RGB；官方 `rgbd_camera.sdf` 未安装且 Fuel 下载失败。
6. 第 7 小步的 `planning_time` 吃满 5.0 s 预算，是否需要放宽容差或延长预算未做实验。

## 9. 阶段 2 的前置清单

进入「差速底盘 + 深度相机」前，以下几点是已被本阶段确认、可直接复用的：

- `gz_ros2_control` 与 `controller_manager` 的加载顺序、`joint_state_broadcaster` 必须在控制器之前 active；
- 清理 Gazebo 残留进程的必要性（MoveIt 首次失败的真实原因是旧进程污染，不是配置错）；
- 一切位姿核对以 `/joint_states` 存在为前提；
- 诊断错误码时必须确认 `num_planning_attempts = 1`；
- 跨机链路要单独验证，不能假设小消息通了就等于图像通了。

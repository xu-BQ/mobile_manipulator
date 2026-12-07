# 阶段 1 第 5 小步：关节轨迹 Action 客户端功能包

本文件记录第 5 小步的交付物与实测证据。第 3、4 小步靠 CLI 手发 goal，本步把它固化为
仓库内可复用、可参数化的 ROS 2 Action 客户端，为后续 MoveIt2 与上位调度提供执行层。

## 1. 本步目标与交付物

- 目标：读取当前关节状态 → 构造单关节增量目标 → 发送 FollowJointTrajectory → 汇报结果。
- 交付物：`ament_python` 功能包 `mobile_manipulator_arm_control`，位于
  `~/mobile_manipulator_ws/src/mobile_manipulator/mobile_manipulator_arm_control/`，
  colcon 从工作区根递归发现，无需改动 workspace 结构。
- 构建结果：`colcon build --packages-select mobile_manipulator_arm_control --symlink-install`
  → `1 package finished [1.18s]`，其中本包 `Finished <<< mobile_manipulator_arm_control [0.92s]`。

## 2. 包结构

| 路径 | 作用 |
| :--- | :--- |
| `package.xml` | format 3，`build_type=ament_python`，依赖 rclpy / sensor_msgs / control_msgs / trajectory_msgs / action_msgs / builtin_interfaces |
| `setup.py` / `setup.cfg` / `resource/` | 注册 console_script `fixed_arm_trajectory_client`，供 `ros2 run` 调用 |
| `mobile_manipulator_arm_control/__init__.py` | 包标记 |
| `mobile_manipulator_arm_control/fixed_arm_trajectory_client.py` | 节点主体 |
| `README.md` | 参数表、运行方式、退出码表 |
| `LICENSE`、`test/test_copyright.py`、`test/test_flake8.py`、`test/test_pep257.py` | 早期 `ros2 pkg create` 脚手架残留，非本步产出，尚未替换为真实测试 |

## 3. 节点设计

1. 关节名固定为 `JOINT_ORDER`：shoulder_pan / shoulder_lift / elbow / wrist_1 / wrist_2 / wrist_3。
2. 订阅 `/joint_states`（队列深度 10），按 `name→position` 建字典；只有六个关节齐全才接受该帧，
   否则丢弃。这样不再依赖 `name` 数组的顺序，也不会用不完整状态构造目标。
3. 目标值来自**实时**首帧状态：`target[i] = current[i]`，仅目标关节 `target[k] += delta_rad`。
   因此不存在硬编码姿态，也不可能因会话不继承状态而退化成 no-op。
4. 客户端侧自检：`abs(target[k]) > max_abs_target_rad`（默认 2π）直接拒绝发送。该自检是
   客户端防线，**不等于**控制器侧保护，不可写成“限位保护已验证”。
5. 单线程 `SingleThreadedExecutor` + `spin_once(0.1)` 轮询，分别等待首帧状态与 Action Server，
   超时即退出，不无限阻塞。
6. 反馈回调按 `desired.time_from_start` 节流 0.5 s 打印一帧，避免 20 Hz 刷屏淹没终端。
7. 结果判定：`status == SUCCEEDED` 且 `result.error_code == 0` 才算成功。

退出码：0 成功；2 `target_joint` 非法；3 等状态超时；4 触发自检上界；5 Action Server 不可用；
6 发送失败；7 Goal 被拒；8 取结果失败；9 执行未成功；130 Ctrl-C。

参数：`delta_rad`=0.2、`duration_sec`=3.0、`target_joint`=shoulder_lift_joint、
`max_abs_target_rad`=2π、`joint_states_timeout_sec`=10.0、`server_timeout_sec`=10.0、
`feedback_print_period_sec`=0.5。

## 4. 实验 A：3 s 轨迹，+0.2 rad

命令（终端 B，终端 A 为 `ros2 launch ur_simulation_gz ur_sim_control.launch.py`）：

    ros2 run mobile_manipulator_arm_control fixed_arm_trajectory_client

前置检查 `ros2 control list_controllers`：`joint_trajectory_controller` 与
`joint_state_broadcaster` 均为 `active`。

节点输出（6 位小数显示）：

- 初始六关节：`[+0.000000, -1.570000, -0.000000, -1.570000, -0.000000, -0.000000]`
- 目标六关节：`[+0.000000, -1.370000, -0.000000, -1.570000, -0.000000, -0.000000]`
- 预期位移：`shoulder_lift_joint -1.570000 -> -1.370000 (Δ=+0.200000 rad, time_from_start=3.0s)`
- Goal `ACCEPTED` → 6 帧反馈 → `SUCCEEDED`、`error_code: 0`、
  `error_string: Goal successfully reached!`、`轨迹执行成功`

反馈帧（`error` 为 `desired - actual`，实测符号一致）：

| 帧 | t_from_start (s) | desired | actual | error |
| :--- | ---: | ---: | ---: | ---: |
| #1 | 0.048 | -1.566800 | -1.568027 | +1.226978e-03 |
| #11 | 0.548 | -1.533467 | -1.534800 | +1.333333e-03 |
| #21 | 1.048 | -1.500133 | -1.501467 | +1.333333e-03 |
| #31 | 1.548 | -1.466800 | -1.468133 | +1.333333e-03 |
| #41 | 2.048 | -1.433467 | -1.434800 | +1.333333e-03 |
| #51 | 2.548 | -1.400133 | -1.401467 | +1.333333e-03 |

后置 `/joint_states --once`（sim sec=211）：

    [1.0095518404879937e-07, -1.3699999571613903, -6.48748796571518e-08,
     -1.5699997883736703, -1.1051012710682464e-07, -1.8955396661410104e-07]

位移核对：以节点显示的初始值 -1.570000 为基准，位移约 +0.2000000 rad；由于初始值仅有
1e-6 显示分辨率，本轮核对精度约 ±5e-7，精确核对交给实验 B。

## 5. 实验 B：6 s 轨迹，+0.2 rad（参数入口验证）

命令：

    ros2 run mobile_manipulator_arm_control fixed_arm_trajectory_client --ros-args -p duration_sec:=6.0

- 初始六关节：`[+0.000000, -1.370000, -0.000000, -1.570000, -0.000000, -0.000000]`
- 目标六关节：`[+0.000000, -1.170000, -0.000000, -1.570000, -0.000000, -0.000000]`
- 预期位移：`-1.370000 -> -1.170000 (Δ=+0.200000 rad, time_from_start=6.0s)` —— 参数生效。
- 12 帧反馈后 `SUCCEEDED`、`error_code: 0`、`Goal successfully reached!`。

反馈帧（除首帧外 error 恒为 +6.666667e-04）：

| 帧 | t (s) | desired | actual | 帧 | t (s) | desired | actual |
| :--- | ---: | ---: | ---: | :--- | ---: | ---: | ---: |
| #1 | 0.048 | -1.368400 | -1.369013 | #61 | 3.048 | -1.268400 | -1.269067 |
| #11 | 0.548 | -1.351733 | -1.352400 | #71 | 3.548 | -1.251733 | -1.252400 |
| #21 | 1.048 | -1.335067 | -1.335733 | #81 | 4.048 | -1.235067 | -1.235733 |
| #31 | 1.548 | -1.318400 | -1.319067 | #91 | 4.548 | -1.218400 | -1.219067 |
| #41 | 2.048 | -1.301733 | -1.302400 | #101 | 5.048 | -1.201733 | -1.202400 |
| #51 | 2.548 | -1.285067 | -1.285733 | #111 | 5.548 | -1.185067 | -1.185733 |

后置 `/joint_states --once`（sim sec=235）：

    [1.0095518404879135e-07, -1.16999995716007, -6.487365029294166e-08,
     -1.569999788371746, -1.1051123245453573e-07, -1.895539666148655e-07]

- 位移：`-1.3699999571613903 → -1.16999995716007`，即 `+0.20000000000132` rad，偏差 `+1.32e-12`。
  此处前态取自实验 A 的后置 echo（两轮之间无其它 goal），故核对精度达到 1e-12 量级。
- 单关节性：两轮 echo 对比，五个非目标关节变化为 pan `-8e-22`、elbow `+1.23e-12`、
  wrist_1 `+1.92e-12`、wrist_2 `-1.11e-12`、wrist_3 `-7.6e-19`，均在浮点噪声量级。

## 6. 执行期跟踪误差：等效约 0.02 s 的时间偏移

把 `error / v` 作为等效时间偏移：

| 实验 | 位移 / 时长 | 速度 v (rad/s) | 稳态 error (rad) | error / v |
| :--- | :--- | ---: | ---: | ---: |
| A | 0.2 / 3 s | 0.066667 | 1.333333e-03 | 0.0200 s |
| B | 0.2 / 6 s | 0.033333 | 6.666667e-04 | 0.0200 s |
| 0003 记录 | 0.2 / 5 s | 0.040000 | 8.0e-04 | 0.0200 s |

速度减半误差精确减半，三组数据给出同一比值 0.02 s。结论限定为：

- 执行期 `desired` 与 `actual` 之间存在**等效约 0.02 s 的恒定时间偏移**，表现为
  `actual` 始终落后 `desired`，误差随速度线性变化、在匀速段保持恒定；
- 首帧误差略小（A 为 1.226978e-03、B 为 6.134890e-04），说明起步阶段尚未进入稳态；
- **不宣称**这 0.02 s 等于控制器更新周期：本轮未查 `update_rate`，也未测控制器内部采样时序；
- **不宣称**这是物理惯性所致：本实验只有运动学层面的 desired/actual 对比，没有力矩或加速度数据。

## 7. 本轮观测到的问题与限制

| 现象 | 影响与处理 |
| :--- | :--- |
| tar 解压到已存在同名目录，叠加了 scaffold 的 `LICENSE` 与 `test/` | 无文件冲突，未覆盖任何既有内容；`package.xml`/`setup.py` 为本步写入 |
| `ros2 topic echo /joint_states --once` 打印 `A message was lost`（total count change:1） | 单帧采样不保证零丢失；因状态稳定，不影响本轮数值；后续单帧采样应视为“一次抽样”而非“唯一真值” |
| 节点以 6 位小数打印关节值 | 显示值分辨率 1e-6；权威数值以后置 echo 为准，实验 A 的位移核对精度因此只有 ±5e-7 |
| 反馈只在运动过程中打印（节流 0.5 s） | 看到的是稳态跟踪滞后；若在轨迹末尾打印，误差会显著变小（0003 的 5 s 末段即如此） |

## 8. 未验证项与结论边界

本轮**已实测**：

- 功能包可构建、`ros2 run` 可启动、`ros2 control` 两个控制器处于 active；
- 从实时状态出发的单关节位移在两轮中分别达到 ±5e-7 与 1e-12 量级精度；
- 参数 `duration_sec` 经 `--ros-args -p` 生效（3 s → 6 s）；
- 终态判定链路（status + error_code）正确给出成功。

本轮**未实测**，不得在文档或简历中表述为已验证：

- 退出码 2/4/5/7/8/9 对应的分支（非法关节名、自检越界、无 Action Server、Goal 被拒、
  取结果失败、执行未成功）全部未触发；`REJECTED` 分支只在 0003 用 CLI 的非法关节名验证过，
  本包未复现；
- 多关节同时运动、连续多次运行累计至限位、往复轨迹；
- `colcon test`（`test/` 仍是脚手架模板，对当前代码会报 copyright/flake8 错误，待替换）；
- 控制器更新频率与上述 0.02 s 的关系；
- 任何真实硬件行为。

## 9. 下一步

第 6 小步：把“手写关节目标”升级为“给末端位姿、由 MoveIt2 规划并执行”，
验证 `move_group` 与本包执行层的衔接，并记录规划成功率、规划耗时与执行误差。

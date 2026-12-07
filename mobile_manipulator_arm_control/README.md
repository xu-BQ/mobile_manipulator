# mobile_manipulator_arm_control

阶段 1：固定基座 UR5e 仿真的关节轨迹 Action 客户端。

## 前置条件

- ROS 2 Humble
- 已能通过 `ur_simulation_gz` 启动 Gazebo + `joint_trajectory_controller`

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

## 运行客户端

```bash
ros2 run mobile_manipulator_arm_control fixed_arm_trajectory_client
```

默认行为：读取当前六关节位置，只给 `shoulder_lift_joint` 增加 `0.2 rad`，
`time_from_start` 为 `3 s`。

## 可调参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `delta_rad` | `0.2` | 目标关节相对当前位置的增量 |
| `duration_sec` | `3.0` | 轨迹时长，写入 `time_from_start` |
| `target_joint` | `shoulder_lift_joint` | 只允许受控六关节之一 |
| `max_abs_target_rad` | `2π` | 客户端侧目标绝对位置上界自检 |
| `joint_states_timeout_sec` | `10.0` | 等待首帧 `/joint_states` 的超时 |
| `server_timeout_sec` | `10.0` | 等待 Action Server 的超时 |
| `feedback_print_period_sec` | `0.5` | 反馈打印的最小时间间隔 |

示例：

```bash
ros2 run mobile_manipulator_arm_control fixed_arm_trajectory_client \
  --ros-args -p delta_rad:=0.2 -p duration_sec:=3.0
```

## 退出码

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

## 代码边界

本包只负责“按当前状态构造单关节微位移并发送 Action”，不做规划、
不做位姿解算、不接触 MoveIt。目标值来自实时 `/joint_states`，
避免使用过期状态构造空操作轨迹。

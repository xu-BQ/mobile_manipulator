# 阶段 1：轨迹执行与安全验证证据文档

## 1. 有效单关节运动与 TF 交叉验证
*   **初始六值**：`[1.0095518404877315e-07, -0.56999999999879, -6.487290309669198e-08, -1.569999788370526, -1.1051208398383046e-07, -1.8955396661582653e-07]`（通过 `/joint_states` 获取的真实值）。
*   **目标六值**：保持其余 5 个关节不变，仅 `shoulder_lift_joint` 增加 0.2 rad。
*   **最终六值**：在 3 秒轨迹执行完成后，`shoulder_lift_joint` 稳定到达目标值，其余关节保持在初始值附近（误差极小）。
*   **验证结论**：Action result 成功返回，且通过 `tf2_echo base_link tool0` 交叉验证，末端位姿随着单关节的 0.2 rad 位移发生了符合正运动学的改变。

## 2. 反馈实验与误差分析
*   **现象**：`desired` 为控制器插值出的期望轨迹，`actual` 为 Gazebo 反馈的实际位置。由于系统响应延迟与惯性，运动过程中 `error` 非零。
*   **结论**：随着时间推移，`actual` 持续逼近 `desired`，`error` 逐渐收敛到极小范围（接近 0.0 但非严格的绝对零，受制于底层物理引擎的计算精度与容差）。

## 3. +1.0 rad 探针（推翻假设）
*   **预测**：由于短时间内突增 1.0 rad，预测会被控制器以违反速度限制为由拒绝。
*   **实测结果**：**ACCEPTED -> SUCCEEDED**（机械臂平滑移动了 1.0 rad 并在 3 秒内完成）。
*   **假设推翻**：这推翻了“3秒转1.0一定被拒”的假设。说明在当前的 3 秒时间窗口内，计算出的角速度并未超越 `joint_limits.yaml` 里的极限（即 1.0 rad / 3s ≈ 0.33 rad/s，远小于 180度/秒 即 3.14 rad/s 的上限）。
*   **结论边界**：本轮实验**并没有**实测出“由于目标过大或路径容差导致的 ABORTED（中止）”情况。只能证明在物理极限内，控制器会正常执行。

## 4. 参数证据溯源
| 证据类型 | 路径 / 来源 | 数值 / 结果 |
| :--- | :--- | :--- |
| **运行参数值** | `ros2 param get /joint_trajectory_controller constraints.shoulder_lift_joint.trajectory` | 0.2 |
| **运行参数值** | `ros2 param get /joint_trajectory_controller constraints.goal_time` | 0.0 |
| **运行参数值** | `ros2 param get /joint_trajectory_controller allow_partial_joints_goal` | False |
| **YAML 配置路径** | `/opt/ros/humble/share/ur_description/config/ur5e/joint_limits.yaml` | 包含 `!degrees` 配置 |
| **URDF 宏引用** | `ur_macro.xacro` | 第 379 行使用 `${shoulder_lift_lower_limit}` 等变量引用 |
| **UR5e 真实限位** | `joint_limits.yaml` 文件解析 | `max_position: 360.0` 度, `min_position: -360.0` 度, `max_velocity: 180.0` 度/秒 |

## 5. 非法关节名探针（输入校验验证）
*   **预测**：REJECTED，无 Result 块，不产生运动。
*   **目标值**：使用精确的当前 6 个位置值，仅第二个关节名改为 `shoulder_lift_joint_typo`。
*   **客户端结果**：`Goal was rejected.`（未打印 Result，因为未进入执行阶段）。
*   **控制器端日志（文件日志实测）**：
    *   **位置**：`~/.ros/log/ign gazebo server_3949_1796637614637.log:99`
    *   **原文**：`[ERROR] [1796643104.631875340] [joint_trajectory_controller]: Incoming joint shoulder_lift_joint_typo doesn't match the controller's joints.`
    *   **说明**：日志确实存在，只是未显示在前台终端。证明了非法关节名在接收校验阶段即被拦截。
*   **探针前后状态对比**：探针前后的 `/joint_states` 6 个值完全一致，未产生可观察运动。

## 6. 结论边界声明
本轮实验仅证明了**非法关节名导致 goal 在接收校验阶段被拒绝**。由于参数与限位的宽裕，本轮**没有**实测出“目标过大被拒”或“路径容差导致的 ABORTED”。所有结论不超出实测范围。

## 7. 失败记录（问题与修正）
*   **早期 No-op**：第二次发送相同目标时瞬间 success，由于起点与终点重合，未触发物理运动验证。
*   **近似值误用**：探针初期使用了近似浮点数作为目标，后修正为从 `/joint_states` 获取的精确原始数值。
*   **客户端消息构造失败（TypeError）**：发送包含科学计数法（如 `1.0e-07`）的指令时，报错 `TypeError('must be real number, not str')`。这是**客户端组装 Action 消息失败，goal 根本没有发出去**，与服务端的校验拒绝是两码事，不混入同一次实验。

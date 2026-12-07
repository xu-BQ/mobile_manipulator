# 阶段 1：轨迹执行、反馈与输入校验证据

## 0. 范围与实验环境

本文记录固定基座 UR5e 在 Gazebo 中的关节轨迹实验，覆盖：

1. 单关节非零位移及 TF 交叉验证；
2. Action 执行反馈中的 `desired / actual / error`；
3. `+1.0 rad` 目标从预测拒绝到实测成功的假设修正；
4. 控制器容差参数与 UR5e 仿真模型限位的来源核对；
5. 非法关节名导致的 Goal 拒绝及控制器日志。

实验环境：ROS 2 Humble、Gazebo Fortress、`gz_ros2_control`、`joint_trajectory_controller`。

Action 接口：

```text
/joint_trajectory_controller/follow_joint_trajectory
control_msgs/action/FollowJointTrajectory
```

除特别说明外，六关节数组顺序固定为：

```text
[shoulder_pan_joint,
 shoulder_lift_joint,
 elbow_joint,
 wrist_1_joint,
 wrist_2_joint,
 wrist_3_joint]
```

本文只写入已有终端输出、截图或源码支持的结论。早期目标值未记录的运动不作为定量证据。

## 1. 有效单关节运动与 TF 交叉验证

### 1.1 初始状态

发送有效 Goal 前，通过以下命令取得一帧 `/joint_states`：

```bash
ros2 topic echo /joint_states --once
```

消息时间为仿真时间 `25.652 s`，六个位置为：

```text
[ 1.0095518404877971e-07,
 -1.56999995716172,
 -6.487552490322858e-08,
 -1.5699997883746597,
 -1.1050951131196884e-07,
 -1.8955396661364124e-07]
```

该帧速度均接近零，可作为静止初始状态。

### 1.2 目标与执行结果

只将 `shoulder_lift_joint` 增加 `0.2 rad`，其余五个关节保持初始目标值，`time_from_start` 设为 `3 s`：

```text
[ 1.0095518404877971e-07,
 -1.36999995716172,
 -6.487552490322858e-08,
 -1.5699997883746597,
 -1.1050951131196884e-07,
 -1.8955396661364124e-07]
```

目标位移：

```text
shoulder_lift_joint:
-1.36999995716172 - (-1.56999995716172) = +0.2 rad
```

客户端收到：

```text
Goal accepted
Result:
  error_code: 0
error_string: Goal successfully reached!
```

### 1.3 最终状态

运动后连续 `/joint_states` 输出已稳定。取其中一帧代表值：

```text
[ 1.0095518404878573e-07,
 -1.3699999571613903,
 -6.487487751406657e-08,
 -1.5699997883736643,
 -1.1051013065558161e-07,
 -1.8955396661358288e-07]
```

`shoulder_lift_joint` 的实际位移约为 `+0.2 rad`，最终位置与目标位置之差约为 `3.3e-13 rad`。其余关节只出现浮点噪声量级变化，未构造其他关节的主动位移。

### 1.4 TF 交叉验证

执行命令：

```bash
ros2 run tf2_ros tf2_echo base_link tool0
```

运动后的稳定输出为：

```text
Translation: [0.183, 0.233, 1.061]
Rotation: in Quaternion (xyzw) [-0.704, 0.071, 0.071, 0.704]
Rotation: in RPY (radian) [-1.571, 0.202, -0.000]
Rotation: in RPY (degree) [-90.000, 11.550, -0.000]
```

此前对相同 home 位形实测的 TF 参考值为：

```text
Translation: [0.001, 0.233, 1.079]
Rotation: in RPY (degree) [-90.000, 0.000, -0.000]
```

注意：上述 home TF 是相同位形的已有参考记录，不宣称与本次初始 `/joint_states` 是同一仿真帧。

运动后 TF 的 pitch 为 `11.550°`，换算约为 `0.2016 rad`，与 `shoulder_lift_joint` 的 `+0.2 rad` 位移在 TF 显示精度内一致；`y = 0.233` 保持不变，`x/z` 随连杆位形改变。关节状态与末端 TF 构成一致的运动证据。

## 2. Action 反馈实验与误差分析

### 2.1 有效反馈实验

另一次干净实验中，将 `shoulder_lift_joint` 从约 `-1.57 rad` 移动到 `-1.37 rad`，`time_from_start` 为 `5 s`。执行期间监听：

```bash
ros2 topic echo /joint_trajectory_controller/follow_joint_trajectory/_action/feedback
```

该 Goal 最终返回：

```text
error_code: 0
error_string: Goal successfully reached!
Goal finished with status: SUCCEEDED
```

### 2.2 两帧反馈数据

下表只列出发生主动运动的 `shoulder_lift_joint`：

| `time_from_start` | `desired.position` (rad) | `actual.position` (rad) | `error.position` (rad) |
|---|---:|---:|---:|
| `4.798 s` | `-1.37808` | `-1.3788799999996826` | `+0.0007999999996826102` |
| `4.950 s` | `-1.372` | `-1.372799999999675` | `+0.0007999999996748386` |

两帧中均有：

```text
error.position ≈ desired.position - actual.position
```

可确认：

- `desired` 是控制器插值得到的期望轨迹状态；
- `actual` 是执行过程中反馈的实际状态；
- `error` 是二者的差异；
- `desired` 和 `actual` 都随轨迹推进发生非零变化，因此这次反馈不是 no-op；
- 两帧末段误差均约为 `8e-4 rad`，没有严格等于零。

这两帧本身不足以证明误差随时间单调下降，也不单独归因于惯性、响应延迟或物理引擎精度。文档结论限定为：实际状态持续接近期望轨迹，末段仍存在可观测的小幅稳态误差。

## 3. `+1.0 rad` 探针：预测被实测推翻

### 3.1 原始预测

实验前写下的预测是：让 `shoulder_lift_joint` 突增 `1.0 rad`，时间设为 `3 s`，目标大概率会被控制器拒绝（Aborted）或直接报错。

预测时曾将起点写为 `-1.57 rad`；实际发送该 Goal 时，前一次运动已使起点约为 `-1.37 rad`，因此实际目标为：

```text
shoulder_lift_joint: -1.37 -> -0.57 rad
位移: +1.0 rad
time_from_start: 3 s
```

### 3.2 实测结果

客户端输出为：

```text
Goal accepted
Result:
  error_code: 0
error_string: Goal successfully reached!
Goal finished with status: SUCCEEDED
```

运动后 `/joint_states` 的一帧为：

```text
[ 1.009551840487764e-07,
 -0.5699999999987942,
 -6.487290309682622e-08,
 -1.569999788370526,
 -1.1051208398392185e-07,
 -1.8955396661574431e-07]
```

因此，实测是 **ACCEPTED → SUCCEEDED**，原拒绝预测不成立。

`1.0 / 3 ≈ 0.33 rad/s` 只能表示平均速度量级，不能据此证明轨迹峰值速度未超过限位。本实验没有计算轨迹峰值速度，也没有验证控制器是否会依据 URDF 速度限位拒绝 Goal。

本实验支持的结论仅为：本次 `+1.0 rad / 3 s` 目标被控制器接受并成功执行；不能推广为所有大幅度目标都会成功，也不能据此声称控制器具备“目标过大即拒绝”的机制。

## 4. 参数与限位证据溯源

### 4.1 控制器配置与运行参数

控制器配置文件：

```text
/opt/ros/humble/share/ur_simulation_gz/config/ur_controllers.yaml
```

其中 `joint_trajectory_controller` 的相关配置为：

```yaml
allow_partial_joints_goal: false
constraints:
  stopped_velocity_tolerance: 0.2
  goal_time: 0.0
  shoulder_lift_joint: { trajectory: 0.2, goal: 0.1 }
```

运行时核对命令及结果：

| 命令参数 | 运行值 | 本文采用的语义边界 |
|---|---:|---|
| `constraints.shoulder_lift_joint.goal` | `0.1` | 目标完成判定的位置容差，不是允许的最大目标位移 |
| `constraints.shoulder_lift_joint.trajectory` | `0.2` | 执行过程中的路径误差容差，不是首点与当前位置之差的上限 |
| `constraints.goal_time` | `0.0` | 当前配置值；本轮未做 Goal 超时动态实验 |
| `allow_partial_joints_goal` | `False` | 不允许只提交部分关节的 Goal；非法关节名还由逐名称校验处理 |

本轮没有实测路径容差违反导致的 `ABORTED`，因此不把这些参数写成已经动态验证的保护结果。

### 4.2 URDF 中的限位引用

文件：

```text
/opt/ros/humble/share/ur_description/urdf/ur_macro.xacro
```

`shoulder_lift_joint` 在第 379 行附近定义为 `revolute`，其 `<limit>` 使用：

```text
${shoulder_lift_lower_limit}
${shoulder_lift_upper_limit}
${shoulder_lift_effort_limit}
${shoulder_lift_velocity_limit}
```

这些行证明 URDF 使用变量配置限位，但变量名本身不是数值证据。

### 4.3 UR5e 仿真模型限位数值

实际数值来源：

```text
/opt/ros/humble/share/ur_description/config/ur5e/joint_limits.yaml
```

`shoulder_lift_joint` 的相关条目为：

```yaml
max_effort: 150.0
max_position: !degrees 360.0
max_velocity: !degrees 180.0
min_position: !degrees -360.0
```

按文件中的角度标记换算：

- 位置范围：`[-360°, +360°]`，即 `[-2π, +2π] rad`；
- 最大速度：`180°/s`，即 `π rad/s`；
- `max_effort` 配置值为 `150.0`。

这些数值是 UR5e 仿真模型配置，不等同于对真实硬件能力的实测认证。

## 5. 非法关节名探针：接收阶段拒绝

### 5.1 实验设计与预测

将合法名称 `shoulder_lift_joint` 改为不存在的 `shoulder_lift_joint_typo`，其余关节名不变，消息仍包含六个关节名。

修正后的预测为：

- Goal 在接收校验阶段被 `REJECTED`；
- 不进入执行阶段，因此没有 Result 块；
- 预计不产生运动。

本次探针的 `positions` 实际为：

```text
[0.0, -0.7090, -0.4872, -1.4851, -1.4395, 1.4367]
```

这组数是探针目标，不是当时读取的当前六值。使用非当前值做拒绝探针属于实验设计上的偏差；后续同类探针应使用当前值，以便即使 Goal 意外被接受，也不会主动构造非预期运动。

### 5.2 客户端结果

```text
Goal was rejected.
```

客户端未打印 Result 块。

### 5.3 控制器侧日志

在已有 ROS 日志中检索到：

```text
~/.ros/log/ign_gazebo_server_3949_1796637614637.log:99
```

原文：

```text
[ERROR] [1796643104.631875340] [joint_trajectory_controller]: Incoming joint shoulder_lift_joint_typo doesn't match the controller's joints.
```

因此，控制器并非默认“静默拒绝”。此前未在前台终端看到日志，只能说明该日志未显示在观察位置，不能说明日志未产生。

### 5.4 探针前后状态

探针前记录的一帧位置：

```text
[ 1.0095518404877315e-07,
 -0.5699999999987942,
 -6.487290309669198e-08,
 -1.569999788370526,
 -1.1051208398383046e-07,
 -1.8955396661582653e-07]
```

探针后记录的一帧位置：

```text
[ 1.0095518404877684e-07,
 -0.5699999999987942,
 -6.487290309677535e-08,
 -1.569999788370526,
 -1.1051208398391934e-07,
 -1.8955396661576906e-07]
```

两帧在浮点噪声量级内一致，未产生可观察运动。

### 5.5 源码解释

Humble 版本源码中，`goal_received_callback` 调用 `validate_trajectory_msg`；后者发现非法关节名时，先通过 `RCLCPP_ERROR` 输出不匹配日志并返回 `false`，随后前者返回 `GoalResponse::REJECT`。

源码参考：

- https://raw.githubusercontent.com/ros-controls/ros2_controllers/humble/joint_trajectory_controller/src/joint_trajectory_controller.cpp
- https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html

该探针验证的是**输入合法性校验**，不能表述为“目标位移过大触发保护”。

## 6. 失败记录与修正

### 6.1 未记录目标的首次运动

早期第一次真实运动使 `tool0` TF 从约 `[0.001, 0.233, 1.079]` 变为 `[-0.416, 0.233, 0.933]`，但当时没有保存产生运动的 Goal 命令及目标六值。因此该记录只能证明系统曾发生运动，不能用于核验单关节位移量，也不作为本文第 1 节的定量证据。

### 6.2 no-op Goal

曾将当前状态几乎原样作为目标再次发送，目标与当前状态只存在浮点噪声量级差异，控制器很快返回成功。该结果没有验证非零位移、轨迹插值或实际执行过程，不能算有效运动验证。

第一次反馈实验也曾因目标与当前值只差约 `2e-7 rad` 而成为 no-op；之后重新构造 `+0.2 rad / 5 s` 轨迹，才取得第 2 节的有效反馈。

### 6.3 当前值误记

一组 `[0.0, -0.7089, -0.4872, -1.4851, -1.4395, 1.4367]` 曾被误写为当前状态，但当时 `/joint_states` 的实际第二关节约为 `-0.57 rad`，其余关节也与该数组不符。本文已将其限定为非法关节名探针的目标值，不再作为当前状态引用。

### 6.4 客户端消息构造失败

另一次发送中出现：

```text
Failed to populate message fields: TypeError('must be real number, not str')
```

该错误发生在客户端填充 Action 消息阶段，Goal 没有发出，与服务端返回 `Goal was rejected.` 是两个不同阶段。

此前多次包含科学计数法的命令能够成功解析，因此不能仅凭这一次报错就断言科学计数法是根因。具体字段及解析原因未定位，本文不作进一步归因。

### 6.5 “静默拒绝”判断修正

曾因为前台终端没有显示红字，而推测控制器默认静默拒绝。后续在 `~/.ros/log` 中找到了明确的 ERROR 日志，并核对到 `validate_trajectory_msg` 内部的日志调用，故撤回该推测。

## 7. 最终结论与边界

本轮已经实测确认：

1. 控制器能够执行单关节 `+0.2 rad` 轨迹，Action 返回成功，最终关节状态与目标一致，TF 变化与关节运动相符；
2. 执行期间可以取得 `desired / actual / error` 反馈，实际状态跟随期望状态，末段误差约为 `8e-4 rad`，不严格为零；
3. 本次 `+1.0 rad / 3 s` 目标被接受并成功执行，原先“目标较大就会拒绝”的预测不成立；
4. 非法关节名会在接收校验阶段导致 Goal 被拒绝，没有 Result 块，也没有可观察运动；
5. 控制器拒绝日志存在于 ROS 日志文件中，不能称为默认静默拒绝。

本轮没有实测或没有完成归因的项目：

- 路径容差违反导致的 `ABORTED`；
- Goal 时间容差超时；
- 轨迹峰值速度及其与限位的定量比较；
- 控制器是否会依据 URDF 位置或速度限位拒绝 Goal；
- 真实机械臂上的安全保护能力；
- 任何“目标位移过大即拒绝”的通用结论。

因此，本阶段可表述为“关节轨迹执行、Action 反馈与非法输入拒绝已在仿真中验证”，不能扩大表述为“机械臂安全保护机制已完整验证”。

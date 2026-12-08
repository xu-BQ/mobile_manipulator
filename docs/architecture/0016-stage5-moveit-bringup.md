# 0016 阶段 5 第 1 小步：把 MoveIt2 接到移动底盘上

日期：2026-12-08
状态：已实测通过（move_group 起在整车模型上，IK/FK 自洽；**没有移动任何关节**）

## 1. 本步做什么，不做什么

做：让 `move_group` 以**整车 URDF**（底盘 + 差速轮 + 相机 + 雷达 + UR5e）为模型跑起来，验证
运动学链路正确 —— 规划组、链、解算器、TF、服务全部可用。

不做：规划、执行、抓取。理由是这三件事各自会引入新的失败面，而"运动学是否可信"必须先
单独成立。IK 都不对的时候去调轨迹，等于同时动两个变量。

## 2. 为什么不能直接用 `ur_moveit_config` 的 SRDF

侦察（`ros2 pkg list` + 安装目录清单）拿到的事实：

- `ur_moveit_config` 里**没有** `config/*.srdf`；
- SRDF 是 `srdf/ur_macro.srdf.xacro`，一个 xacro 宏；
- `launch/ur_moveit.launch.py` 通过 `description_package` / `description_file` 参数读描述，
  但它自己的 SRDF 以 `base_link` 为根。

我们这台车的 URDF 根是 `base_footprint`（`base_footprint_joint` → `base_chassis` → 臂）。
MoveIt 要求**虚拟关节的子 link 必须是 URDF 的根 link**，所以 stock SRDF 直接拿来用会在
模型加载阶段被拒。SRDF 必须自己出。

## 3. 为什么 SRDF 是"生成"的，不是"写"的

SRDF 除了规划组，还要为每一对相邻 link 写 `disable_collisions`。漏一对，MoveIt 就认为
这两个 link 永远碰撞，表现为：**能起、能算 IK、但 plan 永远失败**。

`tools/gen_srdf.py` 从展开后的 URDF 直接读 `parent/child`，自动枚举两类对：
- 相邻对（parent-child），reason=`Adjacent`
- 同父对（两个 link 挂在同一个父上），reason=`SameParent`

这一步顺带证伪了"我以为的 link 清单"：生成结果里出现了 `base_link_inertia`、`ft_frame`、
`base` 三个我事先并不知道的 link（`ur_robot` 宏展开时带出来的）。凭记忆写 SRDF 必错。
实测生成 **36 对** `disable_collisions`。

虚拟关节的 `parent_frame` 取 **`odom`**，不取 `world`：`diff_drive_controller` 已经在发
`odom → base_footprint` 的 TF，规划系就等于里程计系，不会多出一个父节点来抢
`base_footprint`（阶段 3 的 TF 树里 `world` 本来就没有发布者）。

## 4. 参数结构：三次实测修正

我不凭记忆写 Humble 的 MoveIt 参数，改成复用 `ur_moveit_config` 的两份 yaml 内容
（`config/kinematics.yaml` 的 KDL 配置、`config/ompl_planning.yaml` 的 `planner_configs`），
因为那是这台机器上已经跑通过的结构。仍然踩了三个坑，全部由崩溃/日志定位：

**(1) `request_adapters` 是字符串，不是列表**

```
what(): parameter 'ompl.request_adapters' has invalid type:
         expected [string] got [string_array]
```

同一次启动里 `planning_plugins` **接受列表**。两者类型不同，是 Humble 中期改过一次的痕迹。
**不要把这两个"统一成列表"**，照着报错给的期望类型写。

**(2) 适配器类名以本机清单为准**

第一版按 Rolling 的名字写，move_group **不崩**，只打 ERROR：

```
Exception while loading planning adapter plugin
  'default_planner_request_adapters/ValidateWorkspaceBounds':
  According to the loaded plugin descriptions the class ... does not exist.
Declared types are default_planner_request_adapters/AddRuckigTrajectorySmoothing
  default_planner_request_adapters/AddTimeOptimalParameterization
  default_planner_request_adapters/Empty
  default_planner_request_adapters/FixStartStateBounds
  default_planner_request_adapters/FixStartStateCollision
  default_planner_request_adapters/FixStartStatePathConstraints
  default_planner_request_adapters/FixWorkspaceBounds
  default_planner_request_adapters/ResolveConstraintFrames
```

结论：本机是 `FixStartState*` 这一代；Rolling 的 `CheckStartStateBounds` /
`CheckStartStateCollision` / `ValidateWorkspaceBounds` **不存在**。写错名字不崩，只是插不进
链路（plan 少做边界检查）——**这类错只能靠日志抓，不能靠退出码**。

**(3) `moveit_configs_utils` 装了，但不用它**

隔离考虑：builder 需要 `<robot>_moveit_config` 的完整目录约定，我们的包只有一个 SRDF 和
一个 launch。显式写 params 反而每一步都可解释。

## 5. moveit_msgs 的服务名：实测

```
/compute_fk   moveit_msgs/srv/GetPositionFK
/compute_ik   moveit_msgs/srv/GetPositionIK
```

`ComputeIK` 这个类名在本机 `moveit_msgs` 里**不存在**（`from moveit_msgs.srv import ComputeIK`
直接 ImportError）。请求里嵌的是 `PositionIKRequest`，字段：

```
group_name, robot_state, constraints, avoid_collisions,
ik_link_name, pose_stamped, timeout(builtin_interfaces/Duration)
```

因此 `tools/moveit_probe.py` 改成**不 import 具体类名**：查节点图拿真实类型串 → `importlib`
动态取服务类 → 按"类型名以 IKRequest 结尾"找嵌套字段 → 全程打印字段表。换机器/换发行版
不用改代码。

## 6. 实测结果

启动：`base_gazebo.launch.py`（14 s，含 `test_room` spawn）→ `move_group.launch.py`（12 s）。
重启后 `move_group` 日志只剩 `Loading 'move_group/MoveGroupStateValidationService'...` 与
`You can start planning now!`，**无 ERROR**（此前 3 条适配器加载失败消失）。

探针（`tools/moveit_probe.py`，目标 `tool0` 于 `odom` 系 `(0.45, 0.00, 0.40)`，rpy
`(180, 0, 0)` 即工具朝下）：

| 项 | 实测 |
|---|---|
| 当前构型 | `0.000, -1.570, -0.000, -1.570, -0.000, -0.000` |
| IK `error_code` | `1`（SUCCESS） |
| IK 解 | `0.2699, -5.7799, -2.0488, 6.2579, -1.5708, 4.4425` |
| FK 正算 | `(0.4500, 0.0000, 0.4000)` |
| 位置往返误差 | `0.0000 m` |
| 角度往返误差 | `0.000°` |
| 判定 | 位置/角度均通过（阈值 0.001 m / 0.1°） |

结论：SRDF 规划组、`base_link → tool0` 链、KDL 解算器、TF 树全部正确。FK 往返 0.0000 说明
反解与正算用的是同一套模型，没有链端点或 frame 错位。

## 7. 一个必须记下的发现：KDL 不给"就近解"

IK 解里 `shoulder_lift = -5.7799`、`wrist_1 = 6.2579`、`wrist_3 = 4.4425` 都绕过了 ±π，
而当前值是 `-1.570 / -1.570 / 0.000`。同一个末端位姿存在等价的关节表示：

| 关节 | 原始解 | 减 2π 后 | 与当前值之差（原始） | 与当前值之差（等价解） |
|---|---|---|---|---|
| `shoulder_lift` | `-5.7799` | `+0.5033` | `4.21 rad = 241°` | `2.07 rad = 119°` |
| `wrist_1` | `6.2579` | `-0.0253` | `7.83 rad` | `1.55 rad = 88°` |

这不是错误，是 KDL 在关节空间里给出的连续解，它没有"离当前构型最近"的偏好。影响只在
**下一步执行**：直接执行这条解，`shoulder_lift` 会转 241° 而不是 119°。

因此阶段 5 第 2 小步必须处理它：要么以当前状态为种子后用等价解，要么先接受并观察轨迹
时长（并把它写成一条量化对照，而不是"看起来很怪"）。

## 8. 待办（阶段 5 后续）

1. 规划 + 执行：`/move_action` 发 `PositionConstraint`/`OrientationConstraint`，看
   `joint_trajectory_controller` 是否完整跟踪；同时验"臂动时底盘不动"。
2. 就近解处理（见第 7 节）。
3. 夹爪建模（现在 `tool0` 是链端点，没有末端执行器）。
4. 感知 `target_pose` → 抓取目标位姿的变换（阶段 4 的输出进入规划）。

## 9. 复现命令

```bash
# 生成 SRDF（每次 URDF 结构变了都要重跑）
source /opt/ros/humble/setup.bash
xacro src/mobile_manipulator/mobile_manipulator_description/urdf/mobile_manipulator.urdf.xacro \
  > /tmp/mobile_manipulator.urdf
python3 src/mobile_manipulator/tools/gen_srdf.py /tmp/mobile_manipulator.urdf \
  > src/mobile_manipulator/mobile_manipulator_moveit/srdf/mobile_manipulator.srdf

# 编译
cd ~/mobile_manipulator_ws
colcon build --packages-select mobile_manipulator_moveit --symlink-install

# 起仿真，再起 move_group，再验运动学
ros2 launch mobile_manipulator_description base_gazebo.launch.py
ros2 launch mobile_manipulator_moveit move_group.launch.py
python3 ~/tools/moveit_probe.py
```

## 订正（写于 0017 期间）

本文第 3 节曾把 IK 的原始解做 2π 平移得到「就近解」，并据此对比 241° / 119°。实测
（第 2 小步）证明这条路不能用：

* 把 `0.2699, 0.5033, -2.0488, -0.0253, -1.5708, -1.8407` 真发下去后，MoveIt FK 与
  `robot_state_publisher` 的 TF **双双**给出 `tool0 = (0.3789, 0.2570, 0.4000)`、
  `rpy = (180.00, 0.00, 30.93)°`；而目标位姿是 `(0.450, 0.000, 0.400)`、`rpy = (180,0,0)`。
  差 0.2666 m / 30.9°。
* 2π 平移在数学上必然等价，所以更可能是那组数与原始解并非同一分支（抄录或顺序问题，
  未再深追）。结论：**不要手工重映射 IK 解**，直接用 `avoid_collisions=True` 取解。
* 同一个位姿还被 MoveIt 判为自碰撞（`base_chassis` ↔ `upper_arm_link`），详见 0017。

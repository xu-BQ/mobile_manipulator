# 0017 阶段 5 第 2 小步：MoveIt2 规划 + 执行一次

## 0. 这一步要证明什么

第 1 小步只证明了 IK/FK 自洽。自洽不等于能动。本步要拿到的是**一次真实的闭环**：

```
MoveGroup action 接到目标 → OMPL 规划出轨迹 → simple_controller_manager
→ joint_trajectory_controller 执行 → tool0 落在目标位姿上
```

同时回答两个副问题：执行器会不会完整跟踪轨迹、臂的反作用力会不会把整车推走。

结论先说：**闭环成立**。规划 37 点、执行后 tool0 距目标 1.9 mm、姿态差 0.303°、
关节偏差 0.00°、底盘漂移 0.0000 m、控制器日志 `successfully finished` / `SUCCEEDED`。

## 1. 失败序列：三个错误码，一个真因

同一份请求连续失败过三种错误码，看起来像三件事，其实是一件事。

### 1.1 `-16` INVALID_GOAL_CONSTRAINTS（笛卡尔目标）

日志里有一句决定性的：

```
[chomp_planner]: Only joint-space goals are supported
```

解释器叫 CHOMP，它不支持笛卡尔目标。放宽容差（`--tol-pos 0.02 --tol-ang 0.20`）无效，
因为不是松紧问题。

### 1.2 换了四样参数，跑的还是 CHOMP

依次设过 `planning_plugin`、`planning_plugins`、`default_planning_pipeline`、
`planning_pipelines`，`ros2 param get /move_group planning_plugin` 也确认变成了
`ompl_interface/OMPLPlanner`，但 `[chomp_optimizer]` 依旧在迭代、依旧报
`Motion plan is invalid`。

真正的钥匙是**命名空间**：MoveIt 读的是 `ompl.` 下的参数（第 1 小步那次崩溃
`parameter 'ompl.request_adapters' has invalid type` 早就写明了这一点），而上面四样
全写在根命名空间。补上

```python
ompl["planning_plugin"] = "ompl_interface/OMPLPlanner"   # 单数，且在 ompl. 下
```

之后日志立刻变成：

```
Using planning interface 'OMPL'
Loading planning pipeline 'ompl'
MoveGroup context using planning plugin ompl_interface/OMPLPlanner
```

### 1.3 `start_state` 是我们自己在白忙

为了让规划起点明确，工具里灌了 `/joint_states` 全量 10 个关节、`is_diff=false`。
MoveIt 根本不收：

```
Execution of motions should always start at the robot's current state.
Ignoring the state supplied as start state in the motion planning request
```

起点永远取当前状态。这件事不用再折腾了。

### 1.4 真因：`base_chassis` ↔ `upper_arm_link` 自碰撞

`-27` / `-2` 的真因在日志里，和"参数不对"没有关系：

```
Found a contact between 'base_chassis' (type 'Robot link') and 'upper_arm_link'
(type 'Robot link'), which constitutes a collision.
[ERROR] fix_start_state_collision: Start state appears to be in collision
        with respect to group `ur_manipulator`
[ERROR] fix_start_state_collision: Found a valid state near the start state
        at distance 0.629391 after 1 attempts
[ERROR] ompl_interface: Unable to sample any valid states for goal tree
Unable to solve the planning problem
```

两个后果：

* **起点不合法**。规划器不修起点、也不采样目标 → 直接失败。换回 home 目标也一样失败，
  因为当前的臂仍然插在底盘里。
* **目标本身穿模**。之前那个 IK 解是关掉碰撞过滤算出来的假解（第 1 小步为了"只验运动学"
  特意设了 `avoid_collisions=False`），它让 up-arm 从底盘里穿过去，规划器不认。

这是**真实的几何约束**，不是模型写错：UR5e 装在 0.10 m 高底盘顶面中心，臂基座
`base_link` 只比底盘顶高 0.15 m，向下、向近处伸展时 up-arm 会折进底盘。

## 2. 订正：那个"2π 就近解"

0016 里把 IK 原始解做 2π 平移当"就近解"，实测不成立：

| 来源 | tool0 位置 | rpy |
| --- | --- | --- |
| 目标 | (0.450, 0.000, 0.400) | (180, 0, 0) |
| 重映射解实测（FK 与 TF 双份一致） | (0.3789, 0.2570, 0.4000) | (180.00, 0.00, 30.93) |

差 0.2666 m / 30.9°。2π 平移数学上必然等价，所以问题不在平移本身，而是那组数与原始解
并非同一分支（抄录或顺序问题，未再深追）。**结论：不要手工重映射 IK 解。**

## 3. 绕过 MoveIt 先验执行链：`tools/jtc_test.py`

在怀疑"是规划不行还是执行不行"时，把 MoveIt 整个摘掉，直接向
`/joint_trajectory_controller/follow_joint_trajectory` 发一条自造轨迹。

轨迹用余弦缓动 `s(t) = t/T − sin(2πt/T)/2π`（首末端速度为零、单调、峰值速度
`2π/T` 的理论一半量级），`header.stamp = Time()`（全零=立即开始），`goal_tolerance`
显式 0.05 rad（控制器默认是 0，任何残差都会判 `-5`）。

实测两条：

| 项目 | 结果 |
| --- | --- |
| action `error_code` | `0 SUCCESSFUL`，`Goal successfully reached!` |
| 轨迹 | 61 点 / 8.0 s，峰值关节速度 0.519 rad/s |
| 逐关节偏差 | 6 个关节全 `+0.00°`，最大偏差 0.00° |
| 底盘漂移 | `0.0000 m` |

**执行链本身没问题。** 40 kg 底盘 + 零速指令不锁位置，实测臂走完整段也没把车推走。

## 4. 避碰 IK 批扫：`tools/ik_sweep.py`

因为 `avoid_collisions=True` 时 MoveIt 只对**它算出的那一个解**做碰撞过滤，不会帮你换
分支，所以拿一串候选位姿一次问完。姿态统一 `rpy=180,0,0`（工具朝下），坐标系 `odom`：

| 目标 xyz | code | 说明 |
| --- | --- | --- |
| (0.45, 0, 0.40) | 1 | 回算 0.0000 m（避碰过滤后的解；此前手工重映射的那个解不是它） |
| (0.40, 0, 0.52) | 1 | 回算 0.0000 m |
| (0.35, 0, 0.58) | 1 | 回算 0.0000 m |
| (0.30, 0, 0.65) | 1 | 回算 0.0000 m |
| (0.35, 0.20, 0.55) | **-31** | 找不到无碰撞解 —— 侧向 0.20 m 就够不着 |
| (0.25, 0.45, 0.55) | 1 | 回算 0.0000 m |

侧向偏 0.20 m 直接 `-31`，是"底盘吃掉可达空间"最直白的一条证据。

## 5. 闭环实测

```bash
python3 ~/tools/arm_move_test.py --pose 0.300,0.000,0.650 --ik
```

`--ik` 先用带避碰的 IK 把笛卡尔目标解成关节目标，再走关节空间规划 —— 绕开 OMPL 对笛卡尔
目标要在目标附近采样的问题（`Unable to sample any valid states for goal tree` 就是那一步）。

```
IK（避碰）解：shoulder_pan=-2.7509, shoulder_lift=-3.0357, elbow=1.4632,
              wrist_1=0.0018, wrist_2=-1.5708, wrist_3=1.9615
规划 error_code=1        规划轨迹 37 点
规划轨迹逐关节变化：-157.7° / -83.7° / +83.8° / +90.0° / -90.2° / +112.2°
执行后 tool0: t=(0.2987, -0.0003, 0.6514)
             位置误差 0.0019 m   姿态误差 0.303°
目标关节 vs 实际关节：6 个全 ±0.00°，最大偏差 0.00°
底盘漂移：0.0000 m
```

控制器侧日志：

```
Planning attempt 1 of at most 1
sending trajectory to joint_trajectory_controller
Goal request accepted!
Controller 'joint_trajectory_controller' successfully finished
Completed trajectory execution with status SUCCEEDED
Solution was found and executed.
```

`1.9 mm` 的落点误差对一次 157° 的单关节转动来说是干净的。

**读结果时注意两件事：**

1. `MoveGroup` 结果里的 `executed_trajectory` **通常是空的**，执行细节只在控制器日志里。
   拿它当"执行成功"的判据会得出"失败"的错误结论（第一版工具就这么错过）。
2. 每次 IK 解出来的分支可能不同（KDL 按种子和超时挑），这一轮 `--plan-only` 那次给的是
   `shoulder_lift=-2.9179, elbow=+1.8543` 的肘上分支，带执行那次给的是
   `shoulder_lift=-3.0357, elbow=+1.4632`。都满足同一个位姿，落点才是唯一判据。

## 6. 工具与复现

| 工具 | 用途 |
| --- | --- |
| `tools/gen_srdf.py` | 从 URDF 生成 SRDF（36 对 disable_collisions） |
| `tools/moveit_probe.py` | IK/FK 自洽；`--fk "j1..j6"` 单算 FK 与 TF 对撞 |
| `tools/ik_sweep.py` | 批量避碰 IK，一次问多个候选位姿 |
| `tools/jtc_test.py` | 绕过 MoveIt 直发 JTC，只验执行链与底盘漂移 |
| `tools/arm_move_test.py` | MoveGroup 规划 + 执行；`--ik` 把笛卡尔目标先解成关节目标 |

复现最短路径：

```bash
ros2 launch mobile_manipulator_description base_gazebo.launch.py
ros2 launch mobile_manipulator_moveit move_group.launch.py
python3 ~/tools/arm_move_test.py --pose 0.300,0.000,0.650 --ik
```

## 7. 已知局限

* **可达空间被底盘限制**：臂基座只比底盘顶高 0.15 m，向下/向近处伸展会自碰撞。抓取目标
  必须先过 `ik_sweep` 的避碰检查，不能想当然给 `z=0.40`。
* **IK 分支不稳定**：同一位姿不同次调用可能返回肘上/肘下不同解，规划出来的关节行程也
  随之变化（本轮实测 37 点 / 6 个关节转 157°、83°、84°、90°、90°、112°）。要做可复现的
  抓取，需要在 IK 上加种子约束或固定分支策略。
* **底盘不锁位置**：`diff_drive_controller` 收到零速指令就只是不再驱动，位置靠摩擦和 40 kg
  质量撑着。实测漂移 0.0000 m，但这是"目前没漂"，不是"保证不漂"。
* **`base_chassis` ↔ `upper_arm_link` 没被禁用**，这是有意的：它是真实几何约束。若后续做
  纯演示（允许臂穿模），可以从 SRDF 里摘掉，但那时"抓到"就不再代表物理可行。

# 0020 · 阶段 5 第 5 小步：两指夹爪（从"接近"到"能抓"）

## 动机：没有手指，"抓"在物理上不存在

`tool0` 在 URDF 里是**纯坐标系**，没有 collision 几何。实测证据：

```
$ python3 ~/tools/state_check.py --joints "-2.8717,-2.2464,-2.1646,0.3013,1.5708,-1.3009"
valid = False
接触 1 处：base_link_inertia ↔ base_chassis   位置 (-0.090, -0.064, 0.150)

$ python3 ~/tools/state_check.py --joints "0,-1.5708,0,-1.5708,0,0"    # home 对照
valid = False
接触 1 处：base_link_inertia ↔ base_chassis   位置 (-0.090, -0.064, 0.150)
```

两条结论：

1. **`base_link_inertia ↔ base_chassis` 是常量噪声**。臂是固定在底盘上的，
   这两个几何本来就相交；`/check_state_validity` 不套 SRDF 的
   `disable_collisions`（ACM），所以任何状态都会报它。它只能做**相对**判读
   （看接触列表里有没有出现 `grasp_box`），不能当绝对判据。
2. **把 tool0 压到箱心 0.17 时，接触列表里没有 `grasp_box`** —— 臂可以物理插进箱子
   而不碰它，因为最低的真实碰撞体在 `wrist_3_link` 那一层，`tool0` 之下什么都没有。

所以手指必须带 `collision`。这不是美化，是让"抓"这件事在碰撞模型里成立的前提。
顺带解释了两件事：为什么 `--pose 0.45,0,0.17 --ik --plan-only` 能规划成功（目标状态
自身合法），以及为什么 `--cart-drop 0.12` 在箱子进场景后掉到 `fraction=0.917`
（贴近箱顶那一步是腕部在接触）。

## 几何（tool0 坐标系，z 沿法兰外法线；臂朝下时 = 世界 -z）

| 部件 | 尺寸 (x × y × z) | 位置 | 说明 |
|---|---|---|---|
| `gripper_base` | 0.080 × 0.100 × 0.016 | tool z 0 → 0.016 | 固定于 `tool0`，`gripper_base_joint` 偏 0.008 |
| `finger_left_link` | 0.050 × 0.012 × 0.075 | 起始 y=+0.0365，z 0.016 → 0.091 | 内侧 y=+0.0305 |
| `finger_right_link` | 同左 | 起始 y=−0.0365 | 轴取 −y，实现镜像 |

间隙公式（q 为 prismatic 关节位移，两指同一符号）：

    gap(q) = 2 × (0.0365 − 0.006 + q) = 0.061 + 2q

| q | 间隙 | 用途 |
|---|---|---|
| +0.030 | 0.121 | 全开，接近时用 |
| 0.000 | 0.061 | 中性（比箱宽 0.06 宽 1 mm） |
| −0.002 | 0.057 | 夹紧（每侧侵入 1.5 mm，靠侵入产生法向力 → 摩擦） |

为什么两指轴要镜像：若两指都是 +y 轴，+q 会让左指外张、右指内收，控制器就得做
符号转换，且 `scan` 起来全是负值。镜像后一条轨迹、同一个目标值即可，且
`/joint_states` 里两指读数同号，肉眼就能看出是否同步。

## 抓取位姿（与 0018 的差别）

`tool0` 停在箱顶会怎样：base 板占 tool z 0–0.016，若 tool0 = 0.22（箱顶），
板子就在 0.204–0.22，正好与箱体上部相交 —— 所以**抓取高度必须上抬**：

| 量 | 值 |
|---|---|
| 箱顶 | 0.220 |
| 抓取时 tool0 | **0.245**（箱顶 + 0.025） |
| 指尖（tool z=0.091） | 0.154（覆盖箱侧面 0.154–0.220） |
| base 板底（tool z=0.016） | 0.229（离箱顶 9 mm） |
| 预抓取 tool0 | 0.340（不变，指尖在 0.249，离箱顶 29 mm） |
| 直线下降量 | **0.095**（不是 0.120） |

## 控制器

- 两指挂在**同一个** `GazeboSimSystem` 硬件组件上（位置指令），不新增插件。
  臂的 6 关节是 `ur_macro` 自己生成的另一个 `ros2_control` 块，互不影响。
- 新建 `gripper_controller`（`JointTrajectoryController`，两关节），
  `goal` 容差 **0.005 m**。为什么不是 1e-4：真夹住时手指被箱面挡住、到不了指令位置，
  容差太小只会让 action 一直 `aborted`，看不出"夹住"还是"没动"。
- `base_gazebo.launch.py` 里加 `spawn_gripper`，延后 **7.0 s**（比臂晚 1 s，
  避免两个 spawner 抢 controller_manager）。

## SRDF 必须重生成

新增 3 个 link、2 个 prismatic 关节，`gen_srdf.py` 会按 URDF 重新枚举相邻对与同父对
（`gripper_base ↔ finger_*` 属相邻对，`finger_left ↔ finger_right` 属同父对，都会被写进
`disable_collisions`）。**不重生成**的后果：MoveIt 会把手指之间的接触当真碰撞，
表现为规划全部失败。

## 判据（这一小步要看到什么）

1. `ros2 control list_controllers` 里出现 `gripper_controller`，状态 `active`。
2. `/joint_states` 里出现 `finger_left_joint` / `finger_right_joint`。
3. `gripper_test.py --open` → 两指都到 `+0.0300`，间隙 0.1210。
4. `gripper_test.py --close` → 空场下两指到 `−0.0020`，间隙 0.0570。
5. 场景里有箱子时再 `--close`，两指应停在约 ±0.028–0.029（被箱面挡住），
   间隙 ≈0.058–0.060 —— 那才是"真的夹住了"。

## 风险（预判，真踩到了再按现象改）

1. **位置控制 vs 刚性接触**。两指指令 −0.002 时想再往里压 1.5 mm，箱子是自由刚体，
   接触力会把箱子推开或把手指顶住。表现为：箱子被挤走、或 `error_code=-1/超时`。
   应对：先把 q 夹到 +0.000（刚好贴住），再看 `/joint_states` 是否被压回；
   必要时给手指加一点柔性（把 `mu` 降下来不如把 `minDepth` 调小）。
2. **prismatic 位置接口是否被 `gz_ros2_control` 支持**。臂 6 关节用位置指令是通的，
   走的是同一段代码，但 prismatic 是否同样由 `JointPositionController` 兜住，
   要靠这次实测确认。若手指完全不动：先看 `ros2 control list_hardware_interfaces`
   里两个 finger 的 command interface 是否 `available`。
3. **SRDF 忘了重生成**。症状很明显：`move_group` 能起、IK 能算，但 `plan` 永远失败，
   日志里 `Found a contact between 'finger_left_link' and ...`。

## 局限

- 没有指垫柔性、没有力传感，夹持力只能靠侵入深度间接控制。
- 摩擦是 ODE 的 `mu1/mu2`，与真实橡胶指垫差别大；能夹住≠能稳定搬运，
  搬运/放置那一步要重新标定（这一点留给下一步）。

## 订正（首次实测之后）

第一次开合实测：张开到 `+0.0299 / +0.0299`（间隙 0.1208，`error_code=0`）完全正常；
合拢失败 —— **左指一格没动**（恒定 0.0300 = `upper` 限位），右指走到 0.0222 后被
`Aborted due to path tolerance violation` 打断。单指测试进一步确认：`--only left`
也不动，`--only right` 正常（偏差 0.0001）。

`/tmp/gz.log` 里三条线索：

```
[ERROR] [tolerances]: Position Error: -0.005000, Position Tolerance: 0.005000
[WARN] gripper_controller: Aborted due to path tolerance violation
[ERROR] [tolerances]: States tolerance failed for joint 0
```

两处改动：

1. **指片下移 3 mm**（joint origin z 由 0.0455 → 0.0485）。原来指片顶面落在
   `0.008`、底板底面也落在 `0.008` —— **零间隙贴合**。零间隙接触在物理引擎里容易被
   算成穿透，接触力 + `mu=1.0` 摩擦足以把滑轨锁死；单边锁死也正常（求解器迭代顺序
   对两个 joint 不对称）。
   改后指片占 base 帧 `0.011 ~ 0.086`（tool 帧 `0.019 ~ 0.094`），与底板留 3 mm 净空。
2. **补 `velocity` 状态接口**。JTC 的 `stopped_velocity_tolerance` 需要速度状态，
   上一版只给了 `position`；`States tolerance failed for joint 0` 很可能就是这条判据
   在没有速度可读时的误判。

几何随之变化（抓取位姿不变）：

| 量 | 旧 | 新 |
|---|---|---|
| 指片 tool z | 0.016 ~ 0.091 | **0.019 ~ 0.094** |
| 与底板净空 | 0 | **3 mm** |
| 指尖世界 z（tool0=0.245） | 0.154 | **0.151** |

## 订正二：SRDF 少了"距离 2"这一档，装上夹爪后 IK 全灭

夹爪装好、箱子也写进规划场景之后，第一次接近就死在 IK：

```
python3 ~/tools/arm_move_test.py --from-topic --above 0.17 --obj-depth 0.06 --ik --cart-drop 0.095
  第 1~6 次：error_code=-31，换种子再试
【诊断】6 个种子都拿不到无碰撞解，但忽略碰撞后 error_code=1
        → 这个位姿**够得到**，是规划场景里的物体把它占住了
```

这条诊断是**误导性的**。预抓取 tool0 在 `0.3402`、指尖到 `0.246`，离箱顶 `0.22` 还有
26 mm，几何上不可能碰箱子。真正的接触在**机器人自己身上**：

* `gripper_base` 占 tool z `0 ~ 0.016`，`flange` 就是它的安装面 —— 两者天然贴合（零间隙）。
* `gen_srdf.py` 上一版只 disable 了 **Adjacent（父子）** 与 **SameParent（同父）**，
  `flange ↔ gripper_base` 属于 **图上距离 2（祖父—孙）**，没有被 disable。
* 于是这个"焊死"的接触对在**每一帧**都被判定碰撞 → `avoid_collisions=True` 的 IK
  拒绝所有分支 → 6 个种子全 `-31`。同理 `base_link_inertia ↔ base_chassis`
  也是距离 2，正是 `state_check` 里那条恒定的噪声接触。

修法：`gen_srdf.py` 增加 Grandparent（距离 2）一档，并做去重（先出现者优先，
保留更精确的 reason）。离线验证（构造 6 link 的玩具 URDF）：

```
<disable_collisions link1="flange" link2="gripper_base" reason="Grandparent"/>   ← 关键那一对
<disable_collisions link1="tool0" link2="finger_l" reason="Grandparent"/>
<disable_collisions link1="base_chassis" link2="base_link_inertia" reason="Grandparent"/>
```

真机上 `disable_collisions` 的对数从 **47** 增加到 **65 左右**。生成后 move_group
必须重启（规划场景与 ACM 都在它进程里）。

教训：**"IK 全 -31 + 忽略碰撞能解"不等于"目标被物体挡住"**。先怀疑机器人自身的
固定接触对（法兰、安装板、焊死的支架），再看场景物体。

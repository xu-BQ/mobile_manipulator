

https://github.com/user-attachments/assets/ad616b7c-6768-489f-9044-fd8d67df081b



https://github.com/user-attachments/assets/c19704fd-ed4c-4616-997f-6f8219a3475f

# mobile_manipulator — ROS 2 移动操作机器人（UR5e + 差速底盘）

在 **ROS 2 Humble + Gazebo Fortress (gz-sim 6)** 里从零搭的一台移动操作机器人：
六轴 UR5e 机械臂 + 差速底盘 + 深度相机 + 2D 雷达 + 自制的双指夹爪。

打通了完整链路：**建图 → 导航 → 视觉检测 → 3D 位姿解算 → MoveIt 抓取 → 底盘搬运 → 放置**。

```
             ┌──────────────┐   /perception/target_pose (PoseStamped, odom)
  /camera/──▶│ detector_node│──────────────────────────────┐
  image      │ HSV+K 反投影 │                              ▼
  depth      └──────────────┘                    ┌──────────────────┐
                                                 │   arm_move_test  │
  ┌────────────┐   /compute_ik  /plan  /execute  │  抓取/直线段工具  │
  │  move_group │◀───────────────────────────────│  (IK→规划→执行)  │
  └────────────┘                                 └──────────────────┘
        ▲                                                  │
        │ /joint_states, TF                                 │ /gripper_controller/…
  ┌─────┴──────────────┐                          ┌────────┴─────────┐
  │ GazeboSimSystem     │◀── gz_ros2_control ──────│  UR5e + 双指夹爪 │
  │ (一个 controller_   │                          └──────────────────┘
  │  manager 管 4 个控  │
  │  制器)              │
  └────────────────────┘
```

## 实测指标

| 环节 | 指标 |
| --- | --- |
| 相机内参 / 测距 | `fx=fy=554.2563`；标定柱间距实测误差 **0.002 m** |
| 视觉检测（HSV + 深度反投影） | 目标三维位置误差 **0.0071 m**；朝向版误差 0.0012 m |
| MoveIt 抓取位姿 | 末端位置误差 **0.0022 m**，姿态误差 0.45° |
| 双指夹爪 | 张开 0.121 / 中性 0.061 / 夹紧 0.057 m；夹持力 **30 N**（URDF 上限，实测 effort 饱和） |
| 底盘闭环位移 | 原地转 90°：误差 **0.6°**；直行 0.54 m：误差 **9.8 mm** |
| 带载搬运 | 抓持 0.15 kg 箱体行驶 0.54 m，间隙恒 0.0600 m、effort 恒 30 N，**未脱落** |
| 放置落点 | ±3~4 cm（主要来自抓持滑移，见"已知限制"） |

## 一键复现

```bash
bash tools/demo_pick_place.sh
```

脚本自己清场、起仿真、起 MoveIt、摆两张桌子和箱子、抓取、底盘转 90° 走 0.54 m、
放下，最后打印箱心位置（应在 `(0.0, 1.0, 0.17)` 附近）。全程约 3~4 分钟。

## 目录

```
mobile_manipulator_description/   机器人本体：URDF/xacro、控制器、launch、worlds
mobile_manipulator_moveit/        MoveIt 配置（SRDF 由 tools/gen_srdf.py 自动生成）
mobile_manipulator_perception/    HSV + 深度反投影检测节点
tools/                            自写工具（见下）
docs/                            0009~0022 每阶段的实测记录与踩坑归因
```

工具清单（都是自己写的，不是调包）：

| 工具 | 作用 |
| --- | --- |
| `tools/gen_srdf.py` | 从展开后的 URDF 自动生成 SRDF（规划组 + 碰撞矩阵） |
| `tools/arm_move_test.py` | IK 多种子重试 + 2π 折角 + OMPL 规划 + 直线段（cartesian）执行 |
| `tools/gripper_test.py` | 夹爪开合 / 单边 / 逐步扫 / 力读数 |
| `tools/scene_box.py` | 把检测到的箱子写进 MoveIt 规划场景（diff 方式） |
| `tools/state_check.py` | 关节状态碰撞合法性探针（直接读接触列表） |
| `tools/base_move.py` | 底盘里程计闭环直线 / 转向 |
| `tools/ik_sweep.py` / `jtc_test.py` / `moveit_probe.py` | 可达性扫描 / 执行链验证 / MoveIt 接口探针 |

## 关键技术点（这是踩过的坑，不是抄的）

1. **自写 SRDF 生成器 + "刚性连通块"碰撞规则**
   MoveIt 需要知道哪些 link 对永远不可能相碰。人手写 20+ link 的对数必漏。
   脚本按 URDF 的 parent/child 枚举相邻对、同父对，并用**并查集把 fixed 关节串起来的
   link 合成一个刚体**（块内全部 disable）。少了这条，`wrist_3 → flange → tool0 →
   gripper_base` 这段三层固定链会漏 —— 表现是 **IK 六个种子全 `-31`，而"忽略碰撞"却能解**。

2. **`-31` 不等于"够不到"**
   `/compute_ik` 的 `-31` 同时覆盖"运动学无解"和"有解但全部碰撞"。工具在六次失败后
   自动"忽略碰撞再解一次"诊断，并把解喂给 `/check_state_validity` 打印接触对，
   才定位到上面那对固定链。

3. **gz_ros2_control 的 position 接口是速度生成器**
   `joint_velocity = position_proportional_gain × 位置误差 × 更新率`，默认增益 **0.1**。
   夹爪被箱面顶住时推进意愿只有 15 mm/s，接触力撑不起 0.15 kg —— 表现为"贴上了却提不起来"。
   把增益拉到文档稳定上界 **1.0** 后夹持力到 30 N 上限，抓取成立。

4. **"算过"不等于"走过"**
   `/compute_cartesian_path` 只返回可行性比例，不执行。抓取必须走 `/execute_trajectory`，
   直线段（垂直下降 / 垂直提起 / 横向搬运）才能保证指尖贴着箱面走，不被规划器的随机轨迹带偏。

5. **里程计闭环代替定时定速**
   差速轮在仿真里会打滑，且控制器 `cmd_vel_timeout=0.5 s` 会让断流后多滑约 5 cm。
   `base_move.py` 读 `odom→base_footprint` 做 P 控制，误差到 2 cm 才停。

更细的实测过程见 `docs/`：`0016` MoveIt 接入、`0017` 规划执行、`0018` 抓取接近、
`0019` 规划场景、`0020` 夹爪、`0021` 抓取与搬运、`0022` 一键演示。

## 已知限制（诚实列出）

- **放置精度 ±3~4 cm**：主因是抓持时箱体在指间滑 20 mm（指尖夹在箱体上部，握持形心
  高于箱心），不是底盘误差（底盘 9.8 mm）。改进方向：指片加长覆盖箱体中部，或抬起前
  先小幅"找正"。
- **Nav2 尚未参与搬运**：阶段 3 验过建图 + 导航（两目标 SUCCEEDED），但搬运用的是
  里程计闭环。桌子高 0.12 m、雷达高 0.20 m，扫不到桌面，直接接 Nav2 会撞 —— 需要给
  costmap 加基于 `/camera/points` 的高度层。
- **方箱的 `yaw` 不可信**：`minAreaRect` 长短边相等时角度乱跳（0.06×0.06 方箱实测
  报过 -90° 与 35.7°），夹爪朝向只对长条物体可信。
- **面→心补偿是几何先验非测量**：沿相机视线推半个厚度，箱子偏轴时方向不等于箱面法线。

## 依赖

ROS 2 Humble、Gazebo Fortress（gz-sim 6）、`gz_ros2_control`、`moveit2`、
`slam_toolbox`、`nav2`、`ros_gz`、OpenCV、`ur_description`。

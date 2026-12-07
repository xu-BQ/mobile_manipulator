# 0009 阶段 2：移动底盘 + 深度相机（仿真平台层）

本文记录阶段 2 前两个小步的**实测结果**与**被实测纠正的结论**。凡是没实测过的，一律标"待验证"。

---

## 1. 这一段在项目里的位置

按 `0008` 的七层划分，阶段 2 落在**层 2（机器人描述与仿真平台）**，是"物理前提层"，不产生算法价值，但它是后面所有运动与感知的地基。

- **它上面接**：阶段 3 的 SLAM 与 Nav2（要求 `odom` 存在、TF 链连通、`/scan` 或点云可用）、阶段 4 的视觉检测（要求 `/camera` 与 `/camera/points` 有数据且内参已知）。
- **它下面垫**：阶段 1 的 UR5e 机械臂（第 3 小步要把臂的 `base_link` 固连到本阶段的 `base_link`，两条 TF 链合并成一条）。
- **它解决的是**：机器人的"身体"——能不能动、动得准不准、看不看得见。**不解决**"往哪走"和"抓什么"。

一句话：阶段 1 解决"单臂能不能精确到位"，阶段 2 解决"整机有没有身体"，阶段 3/4 才解决"去哪、抓什么"。

---

## 2. 第 1 小步：差速底盘（已通过）

### 2.1 设计取舍

底盘驱动走 `ros2_control` + `gz_ros2_control` 的 `GazeboSimSystem` + `diff_drive_controller`，**不用** Gazebo 原生 `diff_drive` 插件。

- 理由：与机械臂共用同一个 `/controller_manager` 和同一个 `update_rate`，全机只有一套控制器语义，后面加臂不需要第二套调度。
- 代价（官方文档明写）：`velocity` 指令接口是"瞬间给轮子目标速度"，起步会打滑，实际位移与指令存在偏差。

万向轮**只声明 state 接口、不声明 command 接口**。这样它们照样进 `/joint_states`，`robot_state_publisher` 才会发它们的 TF —— 这是阶段 1 的教训（缺 `/joint_states` 时可动关节 TF 不发）。

### 2.2 实测

| 项目 | 实测值 |
|---|---|
| command 接口 | 2 条，`[available] [claimed]` |
| state 接口 | 8 条 |
| 控制器 | `joint_state_broadcaster` + `diff_drive_controller` 均 active |
| `/joint_states` 频率 | 100.0 Hz |
| 里程计初值 | `x ≈ 1.5e-18` |
| 0.2 m/s × 30 条（10 Hz） | `x = 0.680000000`，`y ≈ 3.7e-15`，yaw = 0 |
| `odom→base_footprint` | 恒为 `Translation [0.680, -0.000, 0.000]`，停车 1 s 后不变 |

`0.68` 的归因：`0.68 / 0.2 = 3.4 s` = 发布 3.0 s + `cmd_vel_timeout` 0.5 s 内的尾巴约 0.4 s，**不是打滑**。

---

## 3. 第 2 小步：深度相机（已通过，`camera_info` 除外）

### 3.1 设计

- `camera_link` 固连 `base_link`，`xyz = 0.19 0 0.07`（基座离地 0.10，故绝对高 0.17）
- `camera_optical_frame` 相对 `camera_link` 用 `rpy = (-π/2, 0, -π/2)`（光学坐标系 z 轴朝前）
- `<sensor type="depth">`，640×480，`horizontal_fov = 1.0471975`（60°），15 Hz，`R_FLOAT32`，`clip near 0.05 / far 5`，`<topic>camera</topic>`
- 桥接三条：`/camera`（Image）、`/camera/points`（PointCloud2）、`/camera/camera_info`（CameraInfo）

### 3.2 实测

| 项目 | 实测值 |
|---|---|
| `/camera` 频率 | **15.15 Hz**（sensor `update_rate` 15） |
| `/camera/points` 频率 | **14.8 Hz** |
| `/camera` 图像 | `encoding: 32FC1`、`width: 640`、`height: 480`、`frame_id: camera_link` |
| `/camera/points` | `frame_id: camera_link`、`height 480`、`width 640`、字段 `x/y/z` |
| `tf2_echo base_footprint camera_link` | **`Translation [0.190, 0.000, 0.170]`** |
| `tf2_echo camera_link camera_optical_frame` | **`rpy = (-1.571, -0.000, -1.571)`**（即 -90°, 0, -90°） |
| `/camera/camera_info` | **Gazebo 侧无发布者**（见 3.3-③） |

---

## 4. 四条被实测纠正的结论

### ① `empty.sdf` 缺 `sensors-system`，缺了就是"静默无传感器"

系统自带的 `empty.sdf` 只加载四个系统插件：`Physics`、`UserCommands`、`SceneBroadcaster`、`Contact`。**没有 `ignition-gazebo-sensors-system`**，而所有渲染类传感器（camera / depth / lidar）都由它负责实例化并发话题。

缺了它的表现是**完全静默**：
- `xacro` 正常、`ign sdf -p` 转换后的 SDF 里 `<sensor>` 完整存在
- 模型正常生成、`/clock` 正常走
- **没有一行错误日志、没有相机视锥、话题列表里一条相机话题都没有**

修法：把 stock `empty.sdf` 拷贝成 `worlds/base_world.sdf`，在 `</world>` 前补一个插件：

```xml
<plugin filename="ignition-gazebo-sensors-system"
        name="ignition::gazebo::systems::Sensors">
  <render_engine>ogre2</render_engine>
</plugin>
```

只加这一个插件、其它内容一字不动（单变量），话题总数立刻从 11 涨到 15。

### ② `ign topic -l` 有话题 ≠ 有发布者

`ign topic -l` 会把**只有订阅者**的话题也列出来（Ignition Transport 里话题对象在订阅时即创建）。桥接订阅 `/camera/camera_info` 这件事本身，就让这条话题出现在了 `-l` 的输出里，看起来像"Gazebo 在发"。

**判断 gz 到底有没有发，只能用 `ign topic -i -t <topic>` 看 Publishers 数**，不能用 `-l`。

### ③ Fortress 的 depth 传感器不发布 `camera_info`

- `ign topic -i -t /camera/camera_info` → `No publishers on topic`（0 个发布者）
- ROS 侧 `ros2 topic info -v /camera/camera_info` → Publisher count 1（那是桥接自己建的壳），`ros2 topic hz` 无输出，`echo` 超时
- 环境：`ignition-sensors6 6.9.0`（已高于更新日志里 6.8.0 那条 "[backport fortress] camera info topic published with the right data"）

结论：**这是上游能力缺失，不是配置错误。** 应对：不再从仿真要内参，后续需要时按几何自算
`fx = 320 / tan(30°) = 554.256479`，`cx = 320`、`cy = 240`，`K = [554.256479, 0, 320; 0, 554.256479, 240; 0, 0, 1]`（**待验证**：一旦有节点用上，需实测比对）。

### ④ `<gz_frame_id>` 在离线转换里被丢，运行时 `frame_id` 仍是 `camera_link`

`xacro | ign sdf -p` 的输出里 `<gz_frame_id>` 已被静默丢弃（SDFormat 不认识这个标签）；但运行时 `/camera` 的 `frame_id` 实测就是 **`camera_link`**，不是 Fortress 早期文档所说的 `<模型名>::<link名>`。

含义：这个标签对最终 frame_id 没有决定性作用（可能只是"恰好同名"）。要确认到底是"标签生效"还是"默认就是 link 名"，需做一次去掉标签的对照 —— **未做，待验证**。当前不影响使用，因为 `camera_link` 与 TF 里的 frame 名一致。

---

## 5. 复现该状态的最小命令集

```bash
# 世界文件（若丢失）
cp /usr/share/ignition/ignition-gazebo6/worlds/empty.sdf \
   src/mobile_manipulator/mobile_manipulator_description/worlds/base_world.sdf
# 再在 </world> 前补 sensors-system 插件

colcon build --packages-select mobile_manipulator_description --symlink-install
source install/setup.bash
ros2 launch mobile_manipulator_description base_gazebo.launch.py
```

```bash
ign topic -i -t /camera            # Publishers: 1  ← 唯一可信的"有没有发"判据
ros2 topic hz /camera              # ≈ 15 Hz
ros2 topic hz /camera/points       # ≈ 15 Hz
ros2 run tf2_ros tf2_echo base_footprint camera_link
```

---

## 6. 未做 / 待验证

- `camera_info` 话题已从桥接移除（该传感器不发布），内参改由使用方按几何自算 —— **待接入时验证**
- `gz_frame_id` 是否真正生效，**未做对照实验**
- 机械臂基座尚未固连到 `base_link`（第 3 小步）
- `odom` 与 Gazebo 真实位姿是否一致，**无地面真值对照**（计划用阶段 4 的 `map→odom` 漂移来量化）
- `test/` 下三个脚手架测试（copyright / flake8 / pep257）仍未替换，`colcon test` 从未执行

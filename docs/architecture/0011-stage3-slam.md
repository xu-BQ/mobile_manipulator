# 0011 阶段 3 第 2 小步：slam_toolbox 在线建图

## 0. 本小步在项目里的位置

阶段 3 是"感知与建图"，拆三小步：

| 小步 | 内容 | 状态 |
|---|---|---|
| 3-1 | 2D 雷达装上整车 + 造一个 6 m 测试房间 | 已完成（`/scan` 9.8 Hz、720 线、frame `lidar_link`） |
| **3-2** | **slam_toolbox 在线建图，产出 `/map` 与 `map→odom`，地图落盘** | **本小步** |
| 3-3 | Nav2 用这张图导航 | 未开始 |

本小步是整条链路里第一次出现"**位姿不是真值、而是估出来的**"：前面所有阶段的 `odom→base_footprint` 是轮式编码器积分，和 Gazebo 真值没有对照；从这一小步开始，`map→odom` 由扫描匹配给出，扫描匹配的质量直接决定后面 Nav2 能不能用。

数据流：

```
ignition gz (lidar)  →  ros_gz_bridge  →  /scan (sensor_msgs/LaserScan)
diff_drive_controller →  /tf (odom → base_footprint)
robot_state_publisher →  /tf_static (base_footprint → base_chassis → lidar_link)

/scan + odom→base_footprint  →  slam_toolbox  →  /map (nav_msgs/OccupancyGrid)
                                              →  /tf (map → odom)
```

产出的 `maps/room_map.pgm` + `.yaml` 是下一小步 Nav2 的 `static_layer` 输入。

## 1. 交付内容

| 文件 | 说明 |
|---|---|
| `config/slam_toolbox.yaml` | 基线抄自 `/opt/ros/humble/share/slam_toolbox/config/mapper_params_online_sync.yaml`，只改与本机相关的 7 项 |
| `launch/slam.launch.py` | 包一层上游 `online_sync_launch.py`，再在运行期用 `ros2 param set` 钉住 `use_sim_time` |
| `maps/room_map.pgm` + `room_map.yaml` | 建图产物，120×120 @ 0.05 |
| `CMakeLists.txt` | 安装目录追加 `maps` |

改动的 6 个参数：`odom_frame: odom`、`map_frame: map`、`base_frame: base_footprint`、`scan_topic: /scan`、`resolution: 0.05`、`max_laser_range: 12.0`；另把 `map_update_interval` 设为 2.0、`minimum_travel_distance/heading` 保持 0.3、`enable_interactive_mode: false`。

## 2. 运行顺序（这一步错了后面全错）

```bash
# 终端 A
ros2 launch mobile_manipulator_description base_gazebo.launch.py
# 等约 14 s：三个控制器 active、odom→base_footprint 可解

# 终端 B
ros2 launch mobile_manipulator_description slam.launch.py
```

**顺序不能颠倒。** 先起 slam 再起 Gazebo，slam 会对着一个没有发布者的 `/scan` 和一条不存在的 TF 链干等，日志停在 `CeresSolver: Using SCHUR_JACOBI preconditioner.` 之后一行都没有，看起来和"崩溃"一模一样。

## 3. 实测数据

### 3.1 雷达扇区体检（`tools/scan_report.py`，36 个 10° 扇区）

| 指标 | 结果 |
|---|---|
| `frame_id` / 条数 / 角增量 | `lidar_link` / 720 / 0.008739 |
| `range` | `[0.25, 12.00]` |
| 含近距自撞点（<0.30 m）的扇区 | **0 / 36** |
| 平均距离 > 2.5 m 的扇区 | **33 / 36** |
| 轴向扇区（如 `-90..-80`、`+90..+100`） | 2.97 ~ 3.00（到墙） |
| 对角扇区（如 `-50..-40`、`+40..+50`） | 4.11 ~ 4.18（到墙角） |
| 偏小扇区 | `-150..-140` 1.536、`+20..+30` 1.596、`+30..+40` 1.445 |

结论：雷达 360° 视野完整、无遮挡；3 个偏小扇区正好对应 `box_b`（方位 −140°、距离 1.56）与 `box_a`（方位 +28°、距离 1.70）。

### 3.2 `/map` 与地图

| 时点 | 尺寸 | free(254) | occupied(0) | unknown(205) |
|---|---|---|---|---|
| 车静止（只吃了第一帧） | 119×119 | 5560 | 140 | 8461 |
| 走完 0.6 m 方形后 | 120×120 | **12888** | **483** | **1029** |

- `/map` 发布频率 **0.500 Hz**（`min 2.000s / max 2.000s`），与 `map_update_interval: 2.0` 一致
- 已观测比例：`(12888 + 483) / 14400 = 92.7%`
- 地图 origin 约 `[-3.00, -3.00]`，覆盖 6.0 m 见方，正好是测试房间内表面范围
- 图中两个黑方块位置与 `box_a (1.5, 0.8)`、`box_b (-1.2, -1.0)` 吻合；每个黑块后方有灰色扇形，是障碍物背面的雷达阴影（物理正确）

### 3.3 控制侧的副产物

0.6 m 方形走完，`/diff_drive_controller/odom` 落在 `x = -0.081, y = +0.727`，**未回到原点**。这一条不属于建图，但它说明 0.1 m/s + 0.39 rad/s 的开环指令序列在仿真里也没能闭合成方形，原因待查（可能是第三次转向未生效，也可能是 `timeout` 掐断导致某段只跑了一半），归入阶段 4 的里程计/控制精度量化。

## 4. 五个坑（按踩到的顺序）

### 坑 1：把"上游没起"误诊成"slam 卡死"

现象：`/map` 无输出，slam 日志停在 `CeresSolver` 之后，`ros2 node list` 里看不到 `slam_toolbox`。

真相：Gazebo 那一套（`base_gazebo.launch.py`）根本没有在跑。

决定性证据两条：

- `ros2 topic info -v /scan` → **`Publisher count: 0`**
- `ros2 run tf2_ros tf2_echo odom lidar_link` → `Invalid frame ID "odom" ... frame does not exist`

**判"传感器/建图不工作"先看三件事**：话题有没有发布者、TF 帧存不存在、订阅者有几个。不要先看日志最后一行。

### 坑 2：`Node not found` 不等于节点死了

两次误读：

- 第一次查的是 `/sync_slam_toolbox_node`（launch 里的**进程**名），真实节点名是 `/slam_toolbox`
- 第二次 `ros2 lifecycle get /slam_toolbox` 返回 `Node not found`，但**同一时刻** `ros2 param get /slam_toolbox use_sim_time` 返回 `True`

结论：该发行版里 slam_toolbox 没有暴露 lifecycle 服务，`lifecycle get` 报 `Node not found` 是"没有这个服务"，不是"没有这个节点"。**判节点死活只能用 `ros2 node list` 或 `ros2 param get`。**

### 坑 3：`use_sim_time` 从未真正被证伪过

早期把"Message Filter dropping ... queue is full"归因为"use_sim_time 还是 false（墙钟 vs 仿真钟）"，并据此改成直连 `Node` 传入 `use_sim_time: True`。后来实测 `param get` 一直是 `True` —— **这个归因从一开始就是错的**，因为当时查节点名写错，压根没拿到过参数值。

`queue is full` 的真实来源：slam 刚启动、TF buffer 还是空的时候，前几帧扫描等不到变换，队列满了丢一帧（实测时间戳 `at time 14.700`，之后立即出现 `Registering sensor`）。**是启动瞬态，不是持续故障。**

### 坑 4：直连 `Node` 起不来，必须用上游 launch

`Node(package="slam_toolbox", executable="sync_slam_toolbox_node", name="slam_toolbox", parameters=[yaml, {"use_sim_time": True}])` 起得来参数、起不来功能：日志停在 `CeresSolver` 之后，连 `Registering sensor` 都不打印，`/map` 不出现。改回 `IncludeLaunchDescription(online_sync_launch.py)` 立刻正常。

推测上游 launch 里有节点启动必需的封装（参数装配 / 生命周期处理），**具体机制待验证**，但结论可用：**不要自己手搓 slam_toolbox 的 Node，包一层上游 launch。**

### 坑 5：地图会冻结，"建图必须动"

`slam_toolbox` 只有在车移动超过 `minimum_travel_distance: 0.3 m` 或 `minimum_travel_heading: 0.3 rad` 时才处理新扫描。车停在原地时，它只吃第一帧，地图永久冻在那一帧：

- 表现：白色区域是**从中心辐射的细射线**（每条射线一格宽），而不是实心的一片；四面墙没有黑框；free 格数只有 5560
- 走完 0.6 m 方形后：free 涨到 12888，占用从 140 涨到 483，地图边界从 119 扩到 120

**看到"地图稀疏、只有放射状射线"，先怀疑车没动，不要怀疑雷达。**

### 坑 6：上游 yaml 里的键不一定是真参数

想消掉那句 `[WARN] minimum laser range setting (0.0 m) exceeds the capabilities of the used Lidar (0.2 m)`，在 yaml 里加了 `minimum_laser_range: 0.25`。重启后警告**照旧**。

验证：`ros2 param get /slam_toolbox minimum_laser_range` → **`Parameter not set`**；同一时刻 `ros2 param get /slam_toolbox max_laser_range` → `12.0`（说明 yaml 确实在加载）。

结论：`minimum_laser_range` 不是该节点声明的 ROS 参数，写进 yaml 是空操作，警告来自节点内部默认值且**无害**。贴身自撞点已经在 URDF 的 `range_min 0.25` 处挡掉（`/scan` 的 `range=[0.25, 12.00]` 实测）。

**通用经验：从上游示例 yaml 抄参数时，每加一个键就用 `ros2 param get /节点名 键名` 验一次，返回 `Parameter not set` 的键一律删掉。**

### 附带发现：地图边界刚好裁掉墙

6 m 房间墙内表面在 ±2.975，地图 120×120 @ 0.05 = 6.0 m，边界正好落在墙内表面，墙的占用格被裁在边界上，所以四面墙没有形成连续黑框。Nav2 使用这张图时，边界外是 unknown，需要靠 costmap 的 footprint/inflation 兜底；若一定要黑框，得让建图范围比房间大一圈（后续再处理）。

## 5. 已知限制

- 直连 `Node` 为何起不来，机制未验证（只确认上游 launch 可用）
- 0.6 m 方形未闭合（`y = +0.727`）的原因未定位
- loop closure 是否真的在工作未验证（房间小、没有回环）
- `room_map3.png` 只是可视化产物，交付以 `pgm/yaml` 为准，png 不入库
- 地图边界裁墙（见上）

## 6. 下一步

阶段 3 第 3 小步：Nav2 导航。用 `room_map.yaml` 做 `static_layer`，先只跑 `map_server + amcl + planner + controller` 的最小组合，验证"给定目标点，车能不能绕开两个箱子走过去"。

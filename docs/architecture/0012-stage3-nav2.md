# 0012 阶段 3 第 3 小步：Nav2 导航

## 0. 本小步在项目里的位置

| 小步 | 内容 | 状态 |
|---|---|---|
| 3-1 | 2D 雷达 + 6 m 测试房间 | 已完成（`8d5a9ca`） |
| 3-2 | slam_toolbox 建图 + 地图落盘 | 已完成（`710031d`） |
| **3-3** | **Nav2 用地图导航、绕障** | **本小步** |

这是整个项目第一次**用一张先验地图 + 定位来驱动底盘**。前面所有阶段都是"给指令、看关节/里程计动没动"；从这一步开始，控制器要看地图、要避障、要在 `map` 系里判断"到没到"。

链路：

```
room_map.yaml+pgm → map_server → /map
/scan + /map + odom→base_footprint → amcl → map→odom（修正里程计漂移）
/map + /scan → global_costmap → planner_server → /plan
/plan + /scan → local_costmap → controller_server → cmd_vel_nav
cmd_vel_nav → velocity_smoother → /cmd_vel
/cmd_vel → topic_tools relay → /diff_drive_controller/cmd_vel_unstamped → 底盘
```

## 1. 交付内容

| 文件 | 说明 |
|---|---|
| `config/nav2_params.yaml` | 基线抄上游 `nav2_bringup/params/nav2_params.yaml`，改 7 处（见下） |
| `launch/nav2.launch.py` | 包 `localization_launch.py` + 延迟 5 s 的 `navigation_launch.py` + `cmd_vel` relay |
| `maps/room_map.yaml` | **修 bug**：`image:` 原本写成 `room_map3.pgm`（见坑 2） |

相对上游的 7 处改动：`base_link → base_footprint`；`/odom → /diff_drive_controller/odom`；`robot_radius 0.22 → 0.30`；`max_vel 0.26 → 0.22`；`track_unknown_space: true` + `allow_unknown: false`；AMCL 显式初始位姿；雷达量程 `0.25~12.0`。

其中 **`allow_unknown: false` 是本项目特有的**：3-2 发现地图边界正好落在墙内表面、墙被裁掉一圈，默认 NavFn 允许走 unknown，会把车"规划"到房间外面去。

## 2. 标准启动流程（每次都必须按这个来）

```bash
source /opt/ros/humble/setup.bash && source ~/mobile_manipulator_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
for p in "ros2 launch" "nav2_" "topic_tools" "amcl" "map_server" "controller_server" \
         "planner_server" "bt_navigator" "behavior_server" "smoother_server" \
         "waypoint_follower" "velocity_smoother" "lifecycle_manager" \
         "ros_gz_bridge" "parameter_bridge" "ign gazebo" "ruby" \
         "robot_state_publisher" "spawner" "slam_toolbox"; do pkill -f "$p"; done
ros2 daemon stop
sleep 3
setsid nohup ros2 launch mobile_manipulator_description base_gazebo.launch.py > /tmp/base.log 2>&1 < /dev/null &
sleep 14
setsid nohup ros2 launch mobile_manipulator_description nav2.launch.py > /tmp/nav2.log 2>&1 < /dev/null &
sleep 28
```

四个动作各自解决一个已实测的坑：**逐名 pkill**（`pkill -f "ros2 launch"` 杀不掉子进程）、**`ros2 daemon stop`**（清掉已死节点的缓存名字）、**`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`**（绕开共享内存）、**`setsid`**（后台任务不被挂断信号杀掉）。

**不要同时跑 `slam.launch.py`**：slam 和 amcl 都发布 `map→odom`，会打架。

## 3. 实测数据

### 3.1 目标 1：直线 1 m，验通路

| 项 | 值 |
|---|---|
| 目标 | `(1.0, 0.0)` yaw 0 |
| 结果 | `status = 4 (SUCCEEDED)` |
| `odom` 终点 | `x = 0.787, y ≈ 0` |
| `map` 系终点（随后测得） | `(0.837, 0.186)` |
| 与目标偏差 | 0.236 m |
| `map` 与 `odom` 差 | 0.196 m |

### 3.2 目标 2：必须绕障（核心证据）

| 项 | 值 |
|---|---|
| 目标 | `(2.0, 1.5)`；`box_a` 在 `(1.5, 0.8)` |
| 起点 | 约 `(0.81, 0.01)`，到目标的直线离箱子中心仅 **0.028 m**（等于正撞） |
| 规划路径长度 | **2.84 m**（直线距离 1.803 m） |
| 路径离箱子中心最近距离 | **0.818 m** @ 第 92 个点 `(1.54, 1.62)` |
| 路径形态 | `(0.81,0.01)→(0.67,0.67)→(0.66,0.89)→(0.77,1.29)→(1.06,1.50)→(1.96,1.56)`，先左压再右包 |
| 结果 | `status = 4 (SUCCEEDED)`，日志末行 `[controller_server]: Reached the goal!` |
| 中途 | 一次 `Failed to make progress` → `Aborting handle` → 重规划 → 自愈 |

### 3.3 最终位姿与漂移

| 项 | 值 |
|---|---|
| 目标 | `(2.0, 1.5)` |
| `/amcl_pose`（map 系） | `(1.748, 1.646)` → 偏差 **0.29 m** |
| `odom` 系 | `(1.874, 1.393)` → 偏差 0.16 m |
| `map → odom` 平移 | `(0.418, -0.236)`，模长 **0.478 m** |
| `map → odom` 偏航 | **+15.6°** |

**结论**：整段行程约 3.6 m（1 m + 2.6 m），轮式里程计累计误差达到 **0.478 m 位置 / 15.6° 朝向**。这两个数是阶段 4 的输入 —— 说明了为什么抓取定位不能只靠里程计。

15.6° 的朝向差也解释了那次 `Failed to make progress`：局部代价地图在 `odom` 系、全局路径在 `map` 系，两系朝向差 15°，DWB 一直在纠偏而不前进，触发 15 s 无进展判定。

## 4. 七个坑

### 坑 1：`/cmd_vel` 名字对不上，要中继

上游 `navigation_launch.py` 的路由是 `controller_server → cmd_vel_nav` → `velocity_smoother` → `cmd_vel`（`geometry_msgs/Twist`）。本项目底盘订阅的是 `/diff_drive_controller/cmd_vel_unstamped`（同样 Twist，因为 `use_stamped_vel: false`）。类型一致、名字不同，用 `topic_tools relay` 搭桥。

注意：`behavior_server`（spin/backup 恢复动作）不经过 smoother，直接发 `/cmd_vel`，所以 relay 挂在 `/cmd_vel` 上是正确的。

### 坑 2：地图 yaml 里的 `image:` 文件名错了 → 整条导航链瘫痪

`room_map.yaml` 里写的是 `image: room_map3.pgm` —— 当初用 `map_saver -f room_map3` 存的，后来把 pgm 改名成 `room_map.pgm`，**yaml 里的引用没跟着改**。

故障链（日志逐行可查）：

```
[map_io]: Loading image file: .../room_map3.pgm
[ERROR] [map_io]: Failed to load image file ... Unable to open file (OpenBlob)
[ERROR] [map_server]: Caught exception in callback for transition 10
[WARNING] [lifecycle_manager_localization]: Failed to change state for node: map_server
[ERROR] [lifecycle_manager_localization]: Failed to bring up all requested nodes. Aborting bringup.
```

`map_server` 配置失败 → 定位组 abort → `amcl` 永远停在 `unconfigured` → `map→odom` 从不发布 → `bt_navigator` 拒绝目标。

**表面症状是"BT 拒目标"，真凶在最上面那条 `Unable to open file`。判断顺序应该是：先看 `map_server` 的 configure 日志，再看导航组。**（这个 bug 还被我提交进了仓库，本次一并修掉。）

### 坑 3：`ros2 lifecycle get` 没有超时会挂死；`[N]` 不是实例编号

`ros2 lifecycle get /planner_server` 在某节点没暴露服务时会一直等，把整条命令挂在那里。所有生命周期查询都要套 `timeout 4`。

另外输出里的 `active [3]` 的 `[3]` 是**状态迁移 id**，不是"第 3 个实例"。我曾据此误判"节点重复启动"。

### 坑 4：`pkill -f "ros2 launch"` 杀不掉子节点

launch 主进程被杀后，它派生的 `controller_server`、`cmd_vel_relay`、`ros_gz_bridge` 会变成孤儿继续活着。表现：`ros2 node list` 里同名节点出现两行，两个 lifecycle manager 抢着配置同一批节点，全部卡在 `unconfigured`。

修法：**按可执行名逐个 `pkill -9 -f`**，杀完 `ros2 daemon stop` 清缓存（否则 `node list` 还会显示已死节点的名字，实测杀完仍显示 44 个）。

### 坑 5：Fast DDS 共享内存建不出来

`RTPS_TRANSPORT_SHM Error: Failed init_port fastrtps_port7475: open_and_lock_file failed`

`/dev/shm` 有 7.5 G、只用了 1%，**不是空间问题**，是端口锁文件被僵尸段占用。修法：`export FASTDDS_BUILTIN_TRANSPORTS=UDPv4` 完全禁用共享内存传输。

### 坑 6：`nohup` 挡不住挂断，要用 `setsid`

后台起的 launch 在命令结束后会被 `SIGHUP` 杀掉（表现为 `[1]- 已终止`）。`setsid nohup ... &` 让进程脱离会话，才能跨命令存活。

### 坑 7：`tf2_echo map base_footprint` 会因 AMCL 发布间隔扑空

报 `Lookup would require extrapolation into the past. Requested time 2954.328 but the earliest data is at 2954.400`。AMCL 只在位姿更新时发一次 `map→odom`，查询时刻落在两次发布之间就会失败。

**读 map 系位姿用 `/amcl_pose`，不要用 `tf2_echo`**；要查修正量就用 `tf2_echo map odom`。

## 5. 已知限制

- 地图边界裁掉四面墙（见 3-2 的说明），靠 `allow_unknown: false` 兜底，但代价地图边缘没有 lethal 边界
- 里程计误差 0.478 m / 15.6°（约 3.6 m 行程），尚未做多圈、多点、回环测试
- 只验了两个目标点，未验证长时间连续导航、未验证恢复动作（spin/backup）实际效果
- `progress_checker` 的 15 s 阈值触发过一次误判，是否要放宽到 20 s 待验证
- `room_map3.png` 等可视化产物不入库

## 6. 下一步

阶段 4 视觉：先用深度相机做内参/点云实测标定（已知尺寸物体量距离，把误差写进文档），再做颜色/形状检测 → 像素框 → 反投影 + 点云聚类 → 物体 3D 位姿。这一步的定位精度要跟上面这 0.478 m 的里程计误差对照，说明"为什么抓取必须用视觉而不是里程计"。

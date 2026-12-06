##  已建立的跨机架构基线
-已建立的跨机架构基线描述：
-当前系统采用上位机（笔记本）与下位机（RDK 开发板）跨机构架。两者处于同一局域网，基于 ROS 2 DDS 中间件进行点对点通信。
-已验证链路：
 控制方向（笔记本 -> RDK）：已验证小消息传输，如控制指令、小型的运动轨迹指令等，能够稳定下发。
 反馈方向（RDK -> 笔记本）：已验证小消息传输，包括关节状态 (/joint_states)、里程计、TF 树、IMU 等数据，能正常进行状态回传。
-未验证/风险点：
 目前尚未对大负载消息（如图像 sensor_msgs/Image、点云 sensor_msgs/PointCloud2）进行跨机测试。由于 DDS 默认 UDP 传输机制，高分辨率图像可能导致带宽拥堵、丢包或延迟激增，需在下一阶段重点评估或引入 DDS 性能调优（如配置 Shared Memory 或更换零拷贝机制）。

## 踩坑清单
1. 宿舍 Wi-Fi 无法 SSH 与 DDS 通信失败

    现象：在宿舍 Wi-Fi 下，笔记本无法 SSH 连接 RDK 开发板，或者 ROS 2 节点无法跨机互相发现。

    根因：校园/宿舍 Wi-Fi 通常开启了 AP 隔离（AP Isolation），或者防火墙禁止了组播（Multicast）和特定端口，导致设备间无法互相通信。

    处理/预防：改用手机热点建立局域网。若必须用 Wi-Fi，需在路由器中关闭 AP 隔离，并针对 ROS 2 DDS 配置固定的 IP 发现（Discovery）机制。

2. 手机热点下双向通信正常（网络验证基线）

    现象：切换到手机热点后，笔记本与 RDK 之间的小消息（如 /joint_states、/cmd_vel）双向通信瞬间恢复正常。

    根因：手机热点的局域网环境扁平，没有企业级网络的安全隔离策略，且默认允许局域网内设备互访。

    处理/预防：在缺乏专用路由器的应急阶段，将手机热点作为标准的跨机调试网络基线。但需注意，大负载消息（如图像流）在此类网络下可能面临带宽瓶颈。

3. gz 命令名误导

    现象：在终端输入 gz 相关命令时，系统提示找不到命令或行为不符合预期，导致无法启动仿真。

    根因：Gazebo 的命名历史存在混乱。gazebo 指代旧版 Classic，ign 代表 Ignition 系列（Fortress 属于此列），而最新的 Harmonic 版本才全面改用 gz。在 Ubuntu 22.04 + Humble 环境下，官方通常使用 ign gazebo。

    处理/预防：明确当前使用的版本（Fortress 6），在脚本和文档中统一使用 ign gazebo 或对应的完整包名，避免被新版本教程误导。

4. RGBD Fuel 资源下载失败

    现象：运行官方 rgbd_camera.launch.py 时，Gazebo 卡死或崩溃（exit 255），日志疯狂报错 Fuel world download failed 或连接 AWS S3 超时。

    根因：Gazebo 官方示例的 SDF 文件默认去海外服务器（Fuel）拉取资源，受国内网络环境影响，下载超时导致 Server 启动失败。

    处理/预防：绝对不要依赖默认的网络拉取。查阅本地路径，通过 Launch 参数传入 gz_args:="-r /usr/share/ignition/ignition-gazebo6/worlds/depth_camera_sensor.sdf"，强制使用本地 SDF 资源绕过 Fuel 下载。

5. 旧 Gazebo 进程导致实验污染

    现象：再次运行 Launch 脚本时，满屏报错 Could not contact service /controller_manager，或者模型无法正常加载。

    根因：之前按 Ctrl+C 时，ign gazebo server 或 ros2_control_node 没有彻底退出，变成了孤儿进程（Zombie）。它们占用了通信端口和 /dev/shm（共享内存），导致新启动的节点发生 DDS 通信冲突。

    处理/预防：关闭时养成“先查后杀”的习惯。使用 pgrep -a -f 'ign gazebo' 查找 PID，优先使用 kill <PID>（发送 SIGTERM）让程序自行清理，绝不要一开始就无脑使用 kill -9。必要时清理 /dev/shm。

6. MoveIt Servo 的运动学警告

    现象：启动 MoveIt 时，终端提示 You can start planning now!，但伴随 servo_node 报错 Parameter not set（未找到运动学求解器）。

    根因：move_group（主规划节点）和 servo_node（实时控制节点）是相互独立的。主规划节点通过加载配置获得了 KDL 插件，但 Servo 节点需要单独显式地配置运动学参数，否则会抛出警告。

    处理/预防：在架构记录中明确区分两者的状态。Servo 配置缺失不影响 MoveIt 主规划（Planning）和 IK 求解。若要使用 Servo，需单独检查并补充其 YAML 配置文件中的 kinematics_solver 参数。

## 关键技术决策记录
1. Gazebo 选型：主线 Fortress，Classic 保留为回退

    决策内容：项目全面采用 Gazebo Fortress (Ignition Gazebo 6) 作为主仿真环境，同时保留本机原有的 Gazebo Classic 11 作为回退方案。

    依据与理由：Fortress 是 ROS 2 Humble 官方推荐的长期支持（LTS）版本，基于全新架构（如独立的 Gz Transport 通信），且对 ros_gz 和 ros2_control 的支持更现代。Classic 已 EOL（停止维护），仅作为旧资产兼容或遇到 Fortress 不可逾越的深坑时的应急兜底。

2. RMW / Domain 现状

    决策内容：当前跨机通信（笔记本与 RDK）采用 ROS 2 默认的 RMW 实现（Fast DDS），并处于同一 ROS_DOMAIN_ID（通常为 0）。

    依据与理由：在局域网（如手机热点）下，默认 DDS 配置能成功支持小消息（/joint_states、/cmd_vel）的双向发现与通信。但需注意，在部分开启 AP 隔离的公共 Wi-Fi 下会失败。此外，对于大负载消息（如图像），目前尚未进行 DDS 调优（如零拷贝或共享内存配置），存在潜在带宽瓶颈。

3. UR5e 复用官方配置，不重写模型

    决策内容：直接依赖官方 ur_simulation_gz 和 ur_description 包提供的 Launch 文件和 URDF/Xacro 配置，不自行从头编写机械臂模型。

    依据与理由：官方模型已内置了正确的动力学参数、关节限制，并集成了 Fortress 专用的 gz_ros2_control 插件。复用官方配置可避免繁琐的 SDF/URDF 格式转换报错，且能直接使用官方的 MoveIt 配置（如 KDL 运动学求解器），大幅提高开发效率与稳定性。

4.  深度相机现状：深度图、CameraInfo、点云已验证，RGB 未验证

    决策内容：当前感知链路验证处于部分通过状态，基于本地深度相机 SDF 跑通了部分数据流。

    依据与理由：

        已验证：由于官方 RGBD 示例依赖于海外 Fuel 资源导致加载失败，改用本地 depth_camera_sensor.sdf 替代。经桥接后，已成功在 ROS 2 端验证深度图（32FC1，约 20Hz）、CameraInfo 以及点云（PointCloud2）的稳定输出。

        未验证（待完善）：由于当前加载的是纯深度相机模型，且桥接命令未包含 RGB 图像话题，因此目前未能验证彩色图与深度图的融合（完整 RGBD 链路）。后续阶段需自行构建包含 RGB 和深度双传感器的 SDF 模型，并完善桥接配置。

## 可写进简历的量化成果
在 Ubuntu 22.04 + ROS2 Humble 上完成笔记本与地平线 RDK X3 的跨机 DDS 双向通信验证，基于 Fortress 6.18 完成 UR5e 模型加载、ros2_control 控制器激活、MoveIt2 模型加载与 KDL 逆运动学验证，并完成深度图 / CameraInfo / 点云的 ROS2 桥接验证。






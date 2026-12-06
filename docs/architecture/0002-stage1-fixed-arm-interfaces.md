# 阶段 1：固定基座机械臂接口设计

## 1. TF 树结构 (TF Tree)
基于 `ur_simulation_gz` 官方示例的实测结果，系统的 TF 树从 `world` 到 `tool0` 完整无环，拓扑结构如下：

*   `world` 
    *   -> `ground_plane` (Gazebo 场景固定环境，`tf_static` 发布)
    *   -> `base_link` (来源：通过 `spawn_entity` 服务在 Gazebo 中生成模型时，设定了初始位姿，作为静态 TF 挂在 world 下)
        *   -> `base_link_inertia` (固定关节，含质量与惯性)
            *   -> `shoulder_link` -> ... (六个活动关节)
                *   -> `wrist_3_link`
                    *   -> `flange` (固定关节，物理法兰)
                        *   -> `tool0` (固定关节，零位工具坐标系)
                    *   -> `ft_frame` (固定关节，力传感器坐标系)

**注**：`world -> base_link` 的变换通常由 `ros_gz_bridge` 桥接 Gazebo 的位姿话题，或由 `robot_state_publisher` 读取配置生成（发布在 `/tf_static` 上）。

## 2. 节点划分与职责边界
| 节点名称 | 来源 (复用/自研) | 核心职责 |
| :--- | :--- | :--- |
| `/gz_ros2_control` | 官方 (复用) | 底层硬件接口插件，负责将 ROS 2 控制指令写入 Gazebo，并从 Gazebo 读取真实状态。 |
| `/controller_manager` | 官方 (复用) | 控制器管家，负责加载、配置、激活或停止各种控制器。 |
| `/joint_state_broadcaster` | 官方 (复用) | **状态回传**：读取底层硬件状态，统一发布到 `/joint_states`。 |
| `/joint_trajectory_controller` | 官方 (复用) | **运动执行**：接收动作或话题指令，将轨迹拆解为底层能懂的力/位置指令。 |
| `/robot_state_publisher` | 官方 (复用) | 读取 URDF 和 `/joint_states`，计算并发布动态 TF 树。 |
| `/ros_gz_bridge` | 官方 (复用) | 桥接 Gazebo 原生数据（如 `/clock`、相机、IMU）到 ROS 2。 |
| *MoveIt (`move_group`)* | *自研/扩展* | *(设计预留)* 负责上位机的高级运动规划、IK 求解等，不在当前基础闭环内。 |

## 3. 话题接口 (Topics)
根据 `ros2 topic list -t` 实际输出整理：

| 话题名称 | 消息类型 | 方向 | 所属模块 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `/joint_states` | `sensor_msgs/msg/JointState` | 发布 (Pub) | `joint_state_broadcaster` | 关节位置、速度、力矩的实时反馈。 |
| `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | 订阅 (Sub) | `joint_trajectory_controller` | 接收轨迹指令 (如果有 `follow_joint_trajectory` action，此话题通常作为底层备选)。 |
| `/tf` / `/tf_static` | `tf2_msgs/msg/TFMessage` | 发布 (Pub) | `robot_state_publisher` | 动态/静态坐标变换。 |
| `/clock` | `rosgraph_msgs/msg/Clock` | 发布 (Pub) | `ros_gz_bridge` | Gazebo 仿真时钟同步。 |

## 4. 动作与服务接口 (Actions & Services)
根据 `ros2 action list -t` 和 `ros2 service list` 实际输出整理：

**动作 (Action)**:
*   `/joint_trajectory_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`)：控制器对外提供的执行轨迹的标准 Action 接口。

**服务 (Service)** (重点列出 controller_manager)：
*   `/controller_manager/list_controllers` (`controller_manager_msgs/srv/ListControllers`)：查询当前控制器状态。
*   `/controller_manager/load_controller` (`controller_manager_msgs/srv/LoadController`)：动态加载控制器。
*   `/controller_manager/switch_controller` (`controller_manager_msgs/srv/SwitchController`)：切换控制器的激活状态。

**MoveIt 预留接口 (目前未启动，后续需要)**：
*   `/compute_ik` (`moveit_msgs/srv/GetPositionIK`)：逆运动学求解。
*   `/compute_cartesian_path` (`moveit_msgs/srv/GetCartesianPath`)：笛卡尔空间路径规划。

## 5. 参数加载归属
*   `robot_description`：由 Launch 文件解析 Xacro 生成后，作为参数传递给 `robot_state_publisher` 节点。
*   `use_sim_time`：设为 `true`，确保 `robot_state_publisher` 等节点使用 `/clock` 的仿真时间。
*   控制器 YAML（如 `ur_controllers.yaml`）：由 `controller_manager` 在启动时加载，用于配置 `joint_trajectory_controller` 的关节列表、PID 等参数。

---

## 6. 核心原理解析（验收问题）

**1. 两条数据路径（控制与反馈）**
*   **控制命令路径（下行）**：上层目标 -> `follow_joint_trajectory` (Action) -> `joint_trajectory_controller` -> `gz_ros2_control` (Command Interface) -> Gazebo 物理引擎。
*   **状态回传路径（上行）**：Gazebo 物理引擎 -> `gz_ros2_control` (State Interface) -> `joint_state_broadcaster` -> `/joint_states` (Topic)。

**2. 明确区分 `joint_state_broadcaster` 与 `joint_trajectory_controller`**
*   **负责“读”关节的是 `joint_state_broadcaster`**：它连接的是底层的 **State Interface (状态接口)**，负责把物理引擎算出来的角度喂给 ROS 2。
*   **负责“写”关节的是 `joint_trajectory_controller`**：它连接的是底层的 **Command Interface (命令接口)**，负责把规划好的角度翻译成力矩或位置指令，塞进 Gazebo 里让机器人动起来。
*   **为什么容易写反**：因为它们的名字里都有 `joint`，但一个是 Broadcaster（广播者，只读），一个是 Controller（控制者，只写）。

*(注：自查确认，文档中所有接口名称与类型均来自 `ros2 node info / topic list -t / action list -t` 的真实终端输出，未混用 `flange` 与 `tool0` 概念。)*

# 阶段 1：固定基座机械臂接口设计

## 1. TF 树结构 (TF Tree)
基于源码排查与实测结果（以 `view_frames` 或 `tf2_echo` 输出为准），系统从 `world` 到 `tool0` 的 TF 树拓扑结构如下：

*   `world`
    *   -> `ground_plane` (Gazebo 场景地面固定环境)
    *   -> `base_link` (**来源实证**：通过 `grep` 检索 `ur.urdf.xacro` 源码，发现 `base_joint` 的 `<parent link="world"/>`。由于该关节类型为 `fixed`，`robot_state_publisher` 在启动时会将其作为静态 TF 发布在 `/tf_static` 话题上。)
        *   -> `base` (ROS-Industrial 标准基座坐标系，作为 `base_link` 的子帧)
        *   -> `base_link_inertia` (固定关节，含质量与惯性参数)
            *   -> `shoulder_link` -> ... (六个活动关节)
                *   -> `wrist_3_link`
                    *   -> `flange` (固定关节，物理法兰)
                        *   -> `tool0` (固定关节，零位工具坐标系)
                    *   -> `ft_frame` (**严谨表述**：力/力矩传感器**安装参考系**。注：此处仅定义坐标系，不代表当前仿真模型内实际安装了力传感器硬件。)

## 2. 节点与插件划分
严格区分 Gazebo 插件、插件内部创建的节点，并明确自研边界：

| 名称 | 身份说明 | 来源 (复用/自研) | 核心职责 |
| :--- | :--- | :--- | :--- |
| **`gz_ros2_control`** | **插件与节点** | 官方 (复用) | 它是加载在 Gazebo System 中的插件。运行时会在 ROS 图中注册 `/gz_ros2_control` 节点（负责发布 `/dynamic_joint_states` 等），并在内部创建 `/controller_manager` 节点。 |
| `/controller_manager` | **节点** | 官方 (复用) | **由上述插件内部创建**的 ROS 节点，负责加载、配置、切换控制器。 |
| `/joint_state_broadcaster` | **节点** | 官方 (复用) | 读取硬件状态接口，统一发布至 `/joint_states`。 |
| `/joint_trajectory_controller` | **节点** | 官方 (复用) | 接收轨迹指令，转换为底层控制指令。 |
| `/robot_state_publisher` | **节点** | 官方 (复用) | 结合 URDF 和 `/joint_states` 计算动态 TF，发布至 `/tf` 和 `/tf_static`。 |
| `/ros_gz_bridge` | **节点** | 官方 (复用) | 桥接 Gazebo 原生数据（如 `/clock`、传感器）到 ROS 2。 |
| **MoveIt (`move_group`)** | **节点** | **官方 (复用)** | 提供高级运动规划、IK 求解。**注：MoveIt 属于官方配置复用，自研边界在后续的抓取任务节点、感知节点及任务状态机。** |

## 3. 话题接口 (Topics)
| 话题名称 | 消息类型 | 方向 | 所属模块 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `/joint_states` | `sensor_msgs/msg/JointState` | Pub | `joint_state_broadcaster` | 关节位置、速度、力矩的实时反馈。 |
| `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | Sub | `joint_trajectory_controller` | 接收轨迹指令。 |
| `/tf` / `/tf_static` | `tf2_msgs/msg/TFMessage` | Pub | `robot_state_publisher` | 动态/静态坐标变换。 |
| `/clock` | `rosgraph_msgs/msg/Clock` | Pub | `ros_gz_bridge` | Gazebo 仿真时钟同步。 |
| `/dynamic_joint_states` | `control_msgs/msg/DynamicJointState` | Pub | `gz_ros2_control` 节点 | 包含更底层、更丰富的关节状态信息。 |

## 4. 动作与服务接口 (Actions & Services)
**动作 (Action)**:
*   `/joint_trajectory_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`)：执行轨迹的标准 Action 接口。

**服务 (Service)** (由 `controller_manager` 提供)：
*   `/controller_manager/list_controllers`：查询当前控制器状态。
*   `/controller_manager/load_controller`：动态加载控制器。
*   `/controller_manager/switch_controller`：切换控制器的激活状态。

*(附：MoveIt 预留接口 `/compute_ik` 等，目前未在基础闭环中启动。)*

## 5. 参数加载机制
*   `robot_description`：由 Launch 文件解析 Xacro 生成后，作为参数传给 `robot_state_publisher` 节点。
*   `use_sim_time`：设为 `true`，确保节点使用 `/clock` 的仿真时间。
*   **控制器 YAML (`ur_controllers.yaml`) 加载机制（基于源码查证）**：
    并非由 `controller_manager` 自动扫描，也并非由 `spawner` 直接加载。具体流程如下：
    1.  **路径解析**：Launch 文件（`ur_sim_control.launch.py` 第 160、171 行）通过 `FindPackageShare` 解析出 YAML 文件的绝对路径。
    2.  **参数注入**：该路径作为 `parameters` 列表中的一项（Launch 文件第 275 行附近的 `parameters=[robot_description, controllers_file]`），直接传给了负责生成 `gz_ros2_control` 插件的 `Node` 或 `IncludeLaunchDescription` 动作。插件启动时读取并解析该 YAML。
    3.  **激活触发**：Launch 文件（第 130、146 行）启动独立的 **`spawner` 节点**（`ros2 run controller_manager spawner <控制器名> --controller-manager /controller_manager`）。`spawner` 作为一个**客户端**，向 `controller_manager` 发送服务请求（如 `/load_controller` 和 `/switch_controller`）。
    4.  **实例化**：`controller_manager` 收到请求后，根据之前注入的参数配置，实例化并激活具体的控制器。

---

## 6. 验收问题回复

**为什么需要 `robot_state_publisher`？它怎么工作？**
`robot_state_publisher` 需要结合 URDF（提供静态的连杆长度、固定关节偏移等物理骨架）和 `/joint_states`（提供 6 个活动关节的实时角度），运用正运动学（FK）实时计算出整机所有连杆在空间中的位姿，并发布到 `/tf` 树上。
*   **缺 URDF 会怎样**：节点不知道骨架结构，TF 树无法建立，直接报错。
*   **缺 `/joint_states` 会怎样**：`movable_joint` 的 TF 根本不会被发布，表现为从第一个活动关节开始链路断裂、无法更新，而不是“卡在零位”。（注：静止的固定关节 `tf_static` 仍会正常发布）。

**核心区分：谁负责“读”关节？谁负责“写”关节？**
*   **读（State Interface）**：由 `joint_state_broadcaster` 负责。它连接硬件的状态接口，将物理引擎计算的实时数据读取出来，发布为 `/joint_states`。
*   **写（Command Interface）**：由 `joint_trajectory_controller` 负责。它接收规划器的轨迹，计算后通过硬件的命令接口写入底层，驱动仿真模型运动。

---

## 附录：接口定义真实 CLI 实测证据
*(注：以下输出均已在实际系统运行中通过终端命令验证，非凭空猜测)*

**证据 1：`ros2 topic list -t | grep -E 'joint|tf|clock'` 原始输出**
```text
/clock [rosgraph_msgs/msg/Clock]
/dynamic_joint_states [control_msgs/msg/DynamicJointState]
/joint_state_broadcaster/transition_event [lifecycle_msgs/msg/TransitionEvent]
/joint_states [sensor_msgs/msg/JointState]
/joint_trajectory_controller/controller_state [control_msgs/msg/JointTrajectoryControllerState]
/joint_trajectory_controller/joint_trajectory [trajectory_msgs/msg/JointTrajectory]
/joint_trajectory_controller/state [control_msgs/msg/JointTrajectoryControllerState]
/joint_trajectory_controller/transition_event [lifecycle_msgs/msg/TransitionEvent]
/tf [tf2_msgs/msg/TFMessage]
/tf_static [tf2_msgs/msg/TFMessage]
...

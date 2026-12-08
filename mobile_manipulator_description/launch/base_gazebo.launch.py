import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory("mobile_manipulator_description")
    gz_share = get_package_share_directory("ros_gz_sim")

    xacro_file = os.path.join(desc_share, "urdf", "mobile_manipulator.urdf.xacro")
    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)

    # 系统自带的 empty.sdf 只加载 Physics / UserCommands / SceneBroadcaster / Contact
    # 四个系统插件，没有 sensors-system。缺了它，模型里的 <sensor> 不会渲染、不会
    # 发任何话题，而且全程不报错 —— 所以这里必须用我们自己的世界文件。
    world_file = os.path.join(desc_share, "worlds", "base_world.sdf")
    if not os.path.exists(world_file):
        raise RuntimeError(
            "world file not found: " + world_file
            + "\n请从 /usr/share/ignition/ignition-gazebo6/worlds/empty.sdf 拷贝并补上 "
            "ignition-gazebo-sensors-system 插件"
        )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": "-r -v 3 " + world_file}.items(),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    # 相机：rgbd_camera 一次给出四路，全部桥过去。
    #   /camera/image        彩色 rgb8          （后续检测用）
    #   /camera/depth_image  深度 32FC1，单位米   （像素→空间点的依据）
    #   /camera/points       点云，xyz 已是米     （聚类/求质心用）
    #   /camera/camera_info  内参 K，有真值       （不用再按 hfov 手算）
    # frame_id 统一由 URDF 里的 gz_frame_id 指定为 camera_optical_frame。
    camera_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        ],
        output="screen",
    )

    # 2D 激光雷达：gz.msgs.LaserScan -> sensor_msgs/msg/LaserScan
    scan_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"],
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "robot_description",
            "-name", "mobile_manipulator_base",
            "-z", "0.0",
        ],
        output="screen",
    )

    spawn_jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
        ],
        output="screen",
    )

    spawn_diff_drive = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_drive_controller",
            "--controller-manager", "/controller_manager",
        ],
        output="screen",
    )

    # 臂的控制器名保持 joint_trajectory_controller，与阶段 1 一致
    spawn_jtc = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_trajectory_controller",
            "--controller-manager", "/controller_manager",
        ],
        output="screen",
    )

    # 夹爪两指：单独一条控制器，晚 1 s 起，避免和臂的 spawner 抢 controller_manager
    spawn_gripper = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "gripper_controller",
            "--controller-manager", "/controller_manager",
        ],
        output="screen",
    )

    # 房间与障碍物：作为独立静态模型生成，世界文件本身不动（保持单变量）
    room_file = os.path.join(desc_share, "worlds", "test_room.sdf")
    spawn_room = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-file", room_file,
            "-name", "test_room",
            "-x", "0.0", "-y", "0.0", "-z", "0.0",
        ],
        output="screen",
    )

    return LaunchDescription([
        gz_sim,
        clock_bridge,
        camera_bridge,
        scan_bridge,
        robot_state_publisher,
        # Gazebo 的 create 服务要等世界加载完才就绪，这里按经验给 2 s 余量
        TimerAction(period=2.0, actions=[spawn_room, spawn_entity]),
        # controller_manager 由 gz_ros2_control 插件在模型生成后才创建，故依次延后
        TimerAction(period=4.0, actions=[spawn_jsb]),
        TimerAction(period=5.0, actions=[spawn_diff_drive]),
        TimerAction(period=6.0, actions=[spawn_jtc]),
        TimerAction(period=7.0, actions=[spawn_gripper]),
    ])

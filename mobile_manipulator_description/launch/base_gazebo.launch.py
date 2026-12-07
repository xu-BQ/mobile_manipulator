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

    xacro_file = os.path.join(desc_share, "urdf", "base.urdf.xacro")
    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": "-r -v 3 empty.sdf"}.items(),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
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

    return LaunchDescription([
        gz_sim,
        clock_bridge,
        robot_state_publisher,
        # Gazebo 的 create 服务要等世界加载完才就绪，这里按经验给 2 s 余量
        TimerAction(period=2.0, actions=[spawn_entity]),
        # controller_manager 由 gz_ros2_control 插件在模型生成后才创建，故依次延后
        TimerAction(period=4.0, actions=[spawn_jsb]),
        TimerAction(period=5.0, actions=[spawn_diff_drive]),
    ])

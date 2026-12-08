import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    """Nav2 导航栈：定位（map_server + amcl）+ 导航（planner/controller/bt 等）。

    前置条件（另开终端先跑，且 **不要** 同时跑 slam.launch.py）：
        ros2 launch mobile_manipulator_description base_gazebo.launch.py

    为什么要 relay：
        Nav2 的 controller_server 输出 cmd_vel_nav，velocity_smoother 把它转成
        /cmd_vel（geometry_msgs/Twist）；而本机底盘控制器订阅的是
        /diff_drive_controller/cmd_vel_unstamped（同样是 Twist）。
        类型一致、名字不一致，所以用 topic_tools relay 搭一条桥。

    为什么 navigation 延迟 5 s：
        让 map_server 先把地图加载完、amcl 拿到地图再启动代价地图，
        减少启动期 "Timed out waiting for transform" 之类噪音。
    """
    desc_share = get_package_share_directory("mobile_manipulator_description")
    bringup_share = get_package_share_directory("nav2_bringup")

    map_yaml = os.path.join(desc_share, "maps", "room_map.yaml")
    params_file = os.path.join(desc_share, "config", "nav2_params.yaml")

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, "launch", "localization_launch.py")
        ),
        launch_arguments={
            "map": map_yaml,
            "params_file": params_file,
            "use_sim_time": "true",
            "autostart": "true",
        }.items(),
    )

    navigation = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bringup_share, "launch", "navigation_launch.py")
                ),
                launch_arguments={
                    "params_file": params_file,
                    "use_sim_time": "true",
                    "autostart": "true",
                }.items(),
            )
        ],
    )

    cmd_relay = Node(
        package="topic_tools",
        executable="relay",
        name="cmd_vel_relay",
        output="screen",
        arguments=["/cmd_vel", "/diff_drive_controller/cmd_vel_unstamped"],
    )

    return LaunchDescription([localization, navigation, cmd_relay])

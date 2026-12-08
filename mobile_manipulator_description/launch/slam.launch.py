import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    """用 slam_toolbox 自带的 online_sync_launch.py（它负责生命周期配置），
    再用一次 ros2 param set 把 use_sim_time 强行钉成 true。

    为什么不用直连 Node：slam_toolbox 的节点是生命周期节点，直连 Node 起不来
    （日志停在 CeresSolver 之后，连 "Registering sensor" 都不打印）。

    前置条件（另开终端先跑）：
        ros2 launch mobile_manipulator_description base_gazebo.launch.py
    """
    desc_share = get_package_share_directory("mobile_manipulator_description")
    slam_share = get_package_share_directory("slam_toolbox")

    params_file = os.path.join(desc_share, "config", "slam_toolbox.yaml")

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, "launch", "online_sync_launch.py")
        ),
        launch_arguments={
            "slam_params_file": params_file,
            "use_sim_time": "true",
        }.items(),
    )

    # 保险：无论上面那个 launch 有没有接住 use_sim_time，3 秒后在运行期再钉一次。
    # use_sim_time 是可在运行期修改的参数。
    force_sim_time = TimerAction(
        period=3.0,
        actions=[
            ExecuteProcess(
                cmd=["ros2", "param", "set", "/slam_toolbox", "use_sim_time", "true"],
                output="screen",
            )
        ],
    )

    return LaunchDescription([slam, force_sim_time])

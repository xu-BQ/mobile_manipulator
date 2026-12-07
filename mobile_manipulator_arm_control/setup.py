from setuptools import find_packages, setup

package_name = "mobile_manipulator_arm_control"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="bqaihg",
    maintainer_email="bqaihg@example.com",
    description="固定基座机械臂的执行层：JTC 客户端、MoveIt2 规划执行与位姿目标客户端",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "fixed_arm_trajectory_client = mobile_manipulator_arm_control.fixed_arm_trajectory_client:main",
            "moveit_plan_execute_client = mobile_manipulator_arm_control.moveit_plan_execute_client:main",
            "pose_goal_client = mobile_manipulator_arm_control.pose_goal_client:main",
        ],
    },
)

"""发布机器人描述与静态 TF。

做的事:
  1. robot_state_publisher —— 把 URDF 里的固定关节发布到 /tf_static
     （base_link -> laser_link，以及四个轮子）
  2. 可选 joint_state_publisher —— 给四个 continuous 轮子发零位，避免 RViz 报缺状态

注意:
  odom -> base_link 由 FAST-LIO 发布，本文件不碰。
  如果这里也发一次，TF 树会出现两个父节点，直接炸。

用法:
  ros2 launch sentinel_description description.launch.py
  ros2 launch sentinel_description description.launch.py gui:=true   # 带滑条
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("sentinel_description")
    urdf_path = os.path.join(pkg_share, "urdf", "sentinel.urdf")

    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_desc = f.read()

    use_sim_time = LaunchConfiguration("use_sim_time")
    gui = LaunchConfiguration("gui")

    args = [
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "gui", default_value="false",
            description="true 用 joint_state_publisher_gui（需要图形界面）"),
    ]

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_desc,
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
        }],
    )

    jsp_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen",
        condition=IfCondition(gui),
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
    )

    return LaunchDescription(args + [rsp, jsp_gui])

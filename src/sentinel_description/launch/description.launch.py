"""发布导航用机器人描述。

robot_state_publisher 只负责 URDF 中的固定关节和轮组描述。
动态 TF 链由 gimbal_tf_adapter 统一发布:
  odom -> base_link
  base_link -> gimbal_yaw_link
robot_state_publisher 负责:
  gimbal_yaw_link -> laser_link
  base_link -> wheel_1_link ... wheel_4_link

不要在导航运行时启动 joint_state_publisher_gui，否则它会和
gimbal_tf_adapter 同时发布 base_link -> gimbal_yaw_link。

用法:
  ros2 launch sentinel_description description.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("sentinel_description")
    urdf_path = os.path.join(pkg_share, "urdf", "sentinel.urdf")

    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_desc = f.read()

    use_sim_time = LaunchConfiguration("use_sim_time")
    args = [DeclareLaunchArgument("use_sim_time", default_value="false")]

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

    return LaunchDescription(args + [rsp])

"""底盘桥 + 云台动态 TF 适配器。

通常由定位或建图 launch 自动 include。单独调试时:
  ros2 launch sentinel_bridge base.launch.py
  ros2 launch sentinel_bridge base.launch.py dry_run:=true

TF 链:
  odom -> base_link -> gimbal_yaw_link -> laser_link
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("sentinel_bridge")
    bridge_yaml = os.path.join(pkg_share, "config", "bridge.yaml")
    adapter_yaml = os.path.join(pkg_share, "config", "gimbal_tf_adapter.yaml")

    device = LaunchConfiguration("device")
    dry_run = LaunchConfiguration("dry_run")
    stamp_mode = LaunchConfiguration("stamp_mode")

    args = [
        DeclareLaunchArgument(
            "device", default_value="/dev/ttyACM0",
            description="STM32 的 USB CDC 设备节点"),
        DeclareLaunchArgument(
            "dry_run", default_value="false",
            description="true = 不开串口，只打印底盘帧"),
        DeclareLaunchArgument(
            "stamp_mode", default_value="now",
            description="now=用接收时刻打戳（导航）；input=沿用雷达时间戳（建图）"),
    ]

    bridge = Node(
        package="sentinel_bridge",
        executable="chassis_bridge",
        name="chassis_bridge",
        output="screen",
        parameters=[
            bridge_yaml,
            {
                "device": device,
                "dry_run": ParameterValue(dry_run, value_type=bool),
            },
        ],
    )

    adapter = Node(
        package="sentinel_bridge",
        executable="gimbal_tf_adapter",
        name="gimbal_tf_adapter",
        output="screen",
        parameters=[
            adapter_yaml,
            {"stamp_mode": stamp_mode},
        ],
    )

    return LaunchDescription(args + [bridge, adapter])

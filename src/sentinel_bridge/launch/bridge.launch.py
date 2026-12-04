"""底盘桥 + 可选键盘遥控。

用法:
  # 只起底盘桥
  ros2 launch sentinel_bridge bridge.launch.py

  # 加键盘（需要一个显示环境，xterm 会弹窗）
  ros2 launch sentinel_bridge bridge.launch.py with_keyboard:=true

  # 没有硬件时核对协议：只打日志，不开串口
  ros2 launch sentinel_bridge bridge.launch.py dry_run:=true

注意: 键盘节点必须在真终端里跑才读得到按键。用 launch 起键盘依赖 xterm，
没有图形界面的话请单独开一个终端执行:
  ros2 run sentinel_bridge keyboard_teleop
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
    pkg_share = get_package_share_directory("sentinel_bridge")
    bridge_yaml = os.path.join(pkg_share, "config", "bridge.yaml")

    with_keyboard = LaunchConfiguration("with_keyboard")
    dry_run = LaunchConfiguration("dry_run")
    device = LaunchConfiguration("device")

    args = [
        DeclareLaunchArgument(
            "with_keyboard", default_value="false",
            description="是否在 xterm 里启动键盘遥控"),
        DeclareLaunchArgument(
            "dry_run", default_value="false",
            description="true = 只把帧打到日志，不开串口"),
        DeclareLaunchArgument(
            "device", default_value="/dev/ttyACM0",
            description="STM32 的 USB CDC 设备节点"),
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

    keyboard = Node(
        package="sentinel_bridge",
        executable="keyboard_teleop",
        name="keyboard_teleop",
        output="screen",
        prefix="xterm -e",
        condition=IfCondition(with_keyboard),
    )

    return LaunchDescription(args + [bridge, keyboard])

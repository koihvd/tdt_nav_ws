"""建图模式（带 RViz）。

链路:
  MID360 → FAST-LIO → /cloud_registered(+ /Odometry: odom->base_link)
                             │
                             └→ pointcloud_to_laserscan → /scan
                                                            │
                                     slam_toolbox  ←────────┘
                                          │
                                     /map, map->odom

不启动 AMCL。建图时 map→odom 由 slam_toolbox 发，两个都开 TF 会打架。

跑之前（在你自己的 MobaXterm 终端里）:
  docker exec -it -e DISPLAY=$DISPLAY -e XAUTHORITY=/home/cat/.Xauthority lubancat bash

然后:
  source /opt/ros/humble/setup.bash
  source /home/cat/tdt_nav_ws/install/setup.bash
  ros2 launch sentinel_localization mapping.launch.py driver:=true

建完图保存:
  ros2 run nav2_map_server map_saver_cli -f /home/cat/maps/field

注意:
  建图不需要底盘能动。FAST-LIO 只吃雷达和 IMU，推着车走一样能建。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    this_share = get_package_share_directory("sentinel_localization")
    desc_share = get_package_share_directory("sentinel_description")
    livox_share = get_package_share_directory("livox_ros_driver2")
    fastlio_share = get_package_share_directory("fast_lio")

    slam_params = os.path.join(this_share, "config", "slam_toolbox.yaml")
    rviz_cfg = os.path.join(this_share, "rviz", "mapping.rviz")
    livox_config = os.path.join(livox_share, "config", "MID360_config.json")

    use_sim_time = LaunchConfiguration("use_sim_time")
    driver = LaunchConfiguration("driver")
    with_rviz = LaunchConfiguration("with_rviz")
    map_en = LaunchConfiguration("map_en")

    args = [
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "driver", default_value="false",
            description="是否一起启动 MID360 驱动"),
        DeclareLaunchArgument(
            "with_rviz", default_value="true",
            description="是否打开 RViz（需要 X11）。名字不能叫 rviz —— 会和 fast_lio 的同名参数撞车"),
        DeclareLaunchArgument(
            "map_en", default_value="true",
            description="FAST-LIO 是否累积并发布全量地图点云 /Laser_map"),
    ]

    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_share, "launch", "description.launch.py")),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    livox_driver = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_lidar_publisher",
        output="screen",
        condition=IfCondition(driver),
        parameters=[{
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "xfer_format": 1,
            "multi_topic": 0,
            "data_src": 0,
            "publish_freq": 10.0,
            "output_data_type": 0,
            "frame_id": "laser_link",
            "lvx_file_path": "",
            "user_config_path": livox_config,
            "cmdline_input_bd_code": "livox0000000001",
        }],
    )

    fast_lio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(fastlio_share, "launch", "mapping.launch.py")),
        launch_arguments={
            "config_path": os.path.join(fastlio_share, "config"),
            "config_file": "mid360.yaml",
            "rviz": "false",              # 用自己的 rviz 配置
            "map_en": map_en,
            "use_sim_time": use_sim_time,
        }.items(),
    )

    scan_converter = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        output="screen",
        remappings=[
            ("cloud_in", "/cloud_registered"),
            ("scan", "/scan"),
        ],
        parameters=[{
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "target_frame": "base_link",
            "transform_tolerance": 0.1,
            "min_height": 0.05,
            "max_height": 0.40,
            "angle_min": -3.14159,
            "angle_max": 3.14159,
            "angle_increment": 0.0087,
            "scan_time": 0.1,
            "range_min": 0.15,
            "range_max": 12.0,
            "use_inf": True,
            "inf_epsilon": 1.0,
        }],
    )

    slam = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[
            slam_params,
            {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(with_rviz),
        arguments=["-d", rviz_cfg],
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
    )

    return LaunchDescription(
        args + [description, livox_driver, fast_lio, scan_converter, slam, rviz_node])

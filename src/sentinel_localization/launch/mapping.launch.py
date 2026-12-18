"""建图模式（带 RViz）。

链路:
  MID360 -> FAST-LIO -> /cloud_registered
                  gimbal_tf_adapter -> /Odometry(odom->base_link)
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
  建图时 FAST-LIO 仍然只吃雷达和 IMU，车可以推着走；
  但本 launch 会启动底盘桥和云台 TF 适配器，下位机必须持续上报有效的
  0x0004 云台相对角，否则 odom -> base_link 不会更新。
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
    bridge_share = get_package_share_directory("sentinel_bridge")
    livox_share = get_package_share_directory("livox_ros_driver2")
    fastlio_share = get_package_share_directory("fast_lio")

    slam_params = os.path.join(this_share, "config", "slam_toolbox.yaml")
    rviz_cfg = os.path.join(this_share, "rviz", "mapping.rviz")
    livox_config = os.path.join(livox_share, "config", "MID360_config.json")

    use_sim_time = LaunchConfiguration("use_sim_time")
    driver = LaunchConfiguration("driver")
    with_rviz = LaunchConfiguration("with_rviz")
    map_en = LaunchConfiguration("map_en")
    start_base = LaunchConfiguration("start_base")
    device = LaunchConfiguration("device")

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
        DeclareLaunchArgument(
            "start_base", default_value="true",
            description="是否一起启动底盘桥和云台 TF 适配器"),
        DeclareLaunchArgument(
            "device", default_value="/dev/ttyACM0",
            description="STM32 的 USB CDC 设备节点"),
    ]

    base_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bridge_share, "launch", "base.launch.py")),
        # 建图链路里 /scan 沿用点云原始的雷达时间戳，TF 必须同源，
        # 否则每帧扫描配到 1 s 之前的位姿，图会沿运动方向糊掉。
        launch_arguments={"device": device, "stamp_mode": "input"}.items(),
        condition=IfCondition(start_base),
    )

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
            # 20 mm（相对 base_link，离地约 10 cm）。比原来的 50 mm 低，
            # 能多收到一些低矮障碍；再低就会吃进地面和轮子的点。
            "min_height": 0.02,
            # 雷达光学中心在 base_link 上方 0.4095 m。这里原来写 0.40，
            # 正好把水平那一圈切掉，建图时 /scan 只剩 30~50 条（导航那份
            # localization.launch.py 一直是 0.55，扫出来 100+ 条）。
            "max_height": 0.55,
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
        args + [
            base_stack, description, livox_driver, fast_lio, scan_converter,
            slam, rviz_node,
        ])

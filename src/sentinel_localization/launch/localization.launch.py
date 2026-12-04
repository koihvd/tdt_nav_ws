"""定位模式（建完图之后用）。

和 mapping.launch.py 的区别只有一处：
  map -> odom 由 AMCL 发，不是 slam_toolbox。
  两个都开会打架，所以千万别同时起。

链路:
  MID360 → FAST-LIO → /cloud_registered(odom->base_link)
                             │
                             └→ pointcloud_to_laserscan → /scan
                                                            │
                              map_server(静态图) → AMCL ←───┘
                                                    │
                                              map -> odom, /amcl_pose
                                                    │
                                                loc_guard（只读监控）

用法（在你自己的 MobaXterm 终端里）:
  bash ~/sentry_shell.sh
  ros2 launch sentinel_localization localization.launch.py

换地图:
  ros2 launch sentinel_localization localization.launch.py map:=/home/cat/maps/field.yaml

起始位姿不对（RViz 里激光和墙对不上）:
  RViz 工具栏点 "2D Pose Estimate"，在地上点一下、拖出车头方向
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

    amcl_params = os.path.join(this_share, "config", "amcl_params.yaml")
    loc_guard_params = os.path.join(this_share, "config", "loc_guard.yaml")
    rviz_cfg = os.path.join(this_share, "rviz", "mapping.rviz")
    livox_config = os.path.join(livox_share, "config", "MID360_config.json")

    map_yaml = LaunchConfiguration("map")
    use_sim_time = LaunchConfiguration("use_sim_time")
    driver = LaunchConfiguration("driver")
    start_lio = LaunchConfiguration("start_lio")
    with_rviz = LaunchConfiguration("with_rviz")
    init_x = LaunchConfiguration("init_x")
    init_y = LaunchConfiguration("init_y")
    init_yaw = LaunchConfiguration("init_yaw")

    args = [
        DeclareLaunchArgument(
            "map", default_value="/home/cat/maps/field.yaml",
            description="二维栅格地图的 yaml 路径"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "driver", default_value="false",
            description="是否一起启动 MID360 驱动"),
        DeclareLaunchArgument(
            "start_lio", default_value="true",
            description="是否一起启动 FAST-LIO（里程计已经单独起了就设 false）"),
        DeclareLaunchArgument(
            "with_rviz", default_value="true",
            description="是否打开 RViz"),
        DeclareLaunchArgument("init_x", default_value="0.0"),
        DeclareLaunchArgument("init_y", default_value="0.0"),
        DeclareLaunchArgument("init_yaw", default_value="0.0"),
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
            "rviz": "false",
            "map_en": "false",          # 定位时不要累积全量点云
            "use_sim_time": use_sim_time,
        }.items(),
        condition=IfCondition(start_lio),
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
            # 高度带。min 不能太低否则车一倾斜就把地面切进来；
            # 0.05 能覆盖离地 5cm 以上的障碍（矮桩、台阶、人的脚踝）。
            "min_height": 0.05,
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

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[{
            "yaml_filename": map_yaml,
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
        }],
    )

    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[
            amcl_params,
            {
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "initial_pose": {
                    "x": ParameterValue(init_x, value_type=float),
                    "y": ParameterValue(init_y, value_type=float),
                    "z": 0.0,
                    "yaw": ParameterValue(init_yaw, value_type=float),
                },
            },
        ],
    )

    # map_server 和 amcl 都是生命周期节点，必须有人帮它们 configure + activate
    lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[{
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "autostart": True,
            "node_names": ["map_server", "amcl"],
            "bond_timeout": 0.0,         # 单机测试，不要 bond 超时
        }],
    )

    loc_guard = Node(
        package="sentinel_localization",
        executable="loc_guard",
        name="loc_guard",
        output="screen",
        parameters=[
            loc_guard_params,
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
            description, livox_driver, fast_lio, scan_converter,
            map_server, amcl, lifecycle, loc_guard, rviz_node,
        ])

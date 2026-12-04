"""完整导航（定位 + Nav2）。

组成:
  localization.launch.py   描述/FASL-LIO/点云转激光/map_server/AMCL/loc_guard
  nav2 navigation_launch   bt_navigator / planner / controller / smoother / behaviors
  rviz                     带 2D Goal Pose 的配置

用法（在你自己的 MobaXterm 终端里）:
  bash ~/sentry_shell.sh
  ros2 launch sentinel_localization navigation.launch.py driver:=true

然后在 RViz 里:
  1. 先点 "2D Pose Estimate"，告诉它车现在在哪、朝哪
  2. 再点 "Nav2 Goal"（工具栏那个），点目标位置、拖方向
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    this_share = get_package_share_directory("sentinel_localization")
    nav2_bringup = get_package_share_directory("nav2_bringup")

    nav2_params = os.path.join(this_share, "config", "nav2_params.yaml")
    rviz_cfg = os.path.join(this_share, "rviz", "navigation.rviz")

    map_yaml = LaunchConfiguration("map")
    use_sim_time = LaunchConfiguration("use_sim_time")
    driver = LaunchConfiguration("driver")
    show_rviz = LaunchConfiguration("show_rviz")
    init_x = LaunchConfiguration("init_x")
    init_y = LaunchConfiguration("init_y")
    init_yaw = LaunchConfiguration("init_yaw")

    args = [
        DeclareLaunchArgument(
            "map", default_value="/home/cat/maps/field.yaml"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "driver", default_value="false",
            description="是否一起启动 MID360 驱动"),
        DeclareLaunchArgument(
            "show_rviz", default_value="true",
            description="是否打开 RViz。不能叫 with_rviz —— 会和 included launch 的同名参数串台"),
        DeclareLaunchArgument("init_x", default_value="0.0"),
        DeclareLaunchArgument("init_y", default_value="0.0"),
        DeclareLaunchArgument("init_yaw", default_value="0.0"),
    ]

    # 定位那一半照旧，只是不让它自己开 rviz（下面用导航专用的配置）
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(this_share, "launch", "localization.launch.py")),
        launch_arguments={
            "map": map_yaml,
            "use_sim_time": use_sim_time,
            "driver": driver,
            "with_rviz": "false",
            "init_x": init_x,
            "init_y": init_y,
            "init_yaw": init_yaw,
        }.items(),
    )

    # Nav2 的纯导航栈（不含 map_server / amcl，那两个在上面）
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, "launch", "navigation_launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": nav2_params,
            "autostart": "true",
            "use_composition": "False",
        }.items(),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(show_rviz),
        arguments=["-d", rviz_cfg],
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
    )

    # 兜底激活。
    # nav2_lifecycle_manager 在负载高时会漏掉节点（实测卡在 map_server、
    # controller_server 上过），导致 map_server 不发布地图、AMCL 拿不到图。
    # 这个脚本幂等，会把没到 active 的节点推上去。
    activate = TimerAction(
        period=15.0,
        actions=[ExecuteProcess(
            cmd=["ros2", "run", "sentinel_localization", "activate_nav"],
            output="screen")],
    )

    return LaunchDescription(args + [localization, nav2, rviz_node, activate])

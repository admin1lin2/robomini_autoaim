"""一键 bringup：官方仿真 + 本算法包。

注意：本 launch **不修改**官方仿真，只是通过 IncludeLaunchDescription 调用官方
`robomini_sim/sim.launch.py`，再启动本包的节点。

示例：
    ros2 launch robomini_autoaim bringup.launch.py
    ros2 launch robomini_autoaim bringup.launch.py gui:=true
    ros2 launch robomini_autoaim bringup.launch.py side:=red control_mode:=manual
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """构造 bringup：调用官方 sim.launch.py，再启动本包 autoaim.launch.py。

    返回：
        LaunchDescription，包含官方仿真与自瞄节点。
    """
    sim_share = get_package_share_directory("robomini_sim")
    our_share = get_package_share_directory("robomini_autoaim")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, "launch", "sim.launch.py")),
        launch_arguments={
            "side": LaunchConfiguration("side"),
            "control_mode": LaunchConfiguration("control_mode"),
            "ammo_mode": LaunchConfiguration("ammo_mode"),
            "gui": LaunchConfiguration("gui"),
            "partition": LaunchConfiguration("partition"),
            "render_backend": LaunchConfiguration("render_backend"),
        }.items(),
    )

    autoaim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(our_share, "launch", "autoaim.launch.py")),
        launch_arguments={
            "side": LaunchConfiguration("side"),
            "fire": LaunchConfiguration("fire"),
            "display": LaunchConfiguration("display"),
            "record": LaunchConfiguration("record"),
            "record_path": LaunchConfiguration("record_path"),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("side", default_value="blue"),
        DeclareLaunchArgument("control_mode", default_value="auto"),
        DeclareLaunchArgument("ammo_mode", default_value="unlimited"),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("partition", default_value="robomini"),
        DeclareLaunchArgument("render_backend", default_value="auto"),
        DeclareLaunchArgument("fire", default_value="true"),
        DeclareLaunchArgument("display", default_value="true"),
        DeclareLaunchArgument("record", default_value="false"),
        DeclareLaunchArgument("record_path", default_value="autoaim_demo.mp4"),
        sim,
        autoaim,
    ])

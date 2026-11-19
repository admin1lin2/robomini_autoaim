"""启动 ROBOMINI 自瞄算法节点 + 相机显示节点。

前置条件：官方仿真已在本机运行（ros2 launch robomini_sim sim.launch.py），
或使用 bringup.launch.py 一并启动官方仿真。

示例：
    ros2 launch robomini_autoaim autoaim.launch.py
    ros2 launch robomini_autoaim autoaim.launch.py fire:=false       # 只识别/显示，不开火
    ros2 launch robomini_autoaim autoaim.launch.py record:=true      # 录制标注画面
    ros2 launch robomini_autoaim autoaim.launch.py display:=false record:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    """根据 launch 参数组装自瞄节点与相机显示节点。

    参数：
        side/fire/display/record/record_path/lead 见 generate_launch_description()。
    返回：
        launch.actions 列表（autoaim_node，以及 display=true 时的 camera_view_node）。
    """
    share = get_package_share_directory("robomini_autoaim")
    config = os.path.join(share, "config", "autoaim.yaml")

    side = LaunchConfiguration("side").perform(context).strip()
    fire = LaunchConfiguration("fire").perform(context).strip().lower() in ("1", "true", "yes", "on")
    display = LaunchConfiguration("display").perform(context).strip().lower() in ("1", "true", "yes", "on")
    record = LaunchConfiguration("record").perform(context).strip().lower() in ("1", "true", "yes", "on")
    record_path = LaunchConfiguration("record_path").perform(context).strip()
    lead = LaunchConfiguration("lead").perform(context).strip().lower() in ("1", "true", "yes", "on")

    autoaim = Node(
        package="robomini_autoaim",
        executable="autoaim_node",
        name="robomini_autoaim",
        output="screen",
        parameters=[
            config,
            {
                "side": side,
                "enable_fire": fire,
                "lead": lead,
                "use_sim_time": True,
                "publish_annotated": display,
                "record_path": record_path if record else "",
            },
        ],
        # 节点正常退出（例如 small 卡死 / 进入 big 时主动 shutdown）时，
        # 同步结束本 launch，避免相机显示节点残留。
        on_exit=Shutdown(reason="autoaim finished"),
    )

    camera_view = Node(
        package="robomini_autoaim",
        executable="camera_view_node",
        name="camera_view",
        output="screen",
        parameters=[
            config,
            {
                "display": display,
                "record_path": "",
                "use_sim_time": True,
            },
        ],
        condition=IfCondition(LaunchConfiguration("display")),
    )

    return [autoaim, camera_view]


def generate_launch_description():
    """构造 launch 描述：声明参数并绑定 _launch_setup 回调。"""
    return LaunchDescription([
        DeclareLaunchArgument("side", default_value="blue", description="blue / red"),
        DeclareLaunchArgument("fire", default_value="true", description="是否允许开火"),
        DeclareLaunchArgument("lead", default_value="false", description="是否启用运动提前量"),
        DeclareLaunchArgument("display", default_value="true", description="是否打开 OpenCV 实时窗口"),
        DeclareLaunchArgument("record", default_value="false", description="是否录制标注视频"),
        DeclareLaunchArgument("record_path", default_value="autoaim_demo.mp4",
                              description="录制输出路径（mp4）"),
        OpaqueFunction(function=_launch_setup),
    ])

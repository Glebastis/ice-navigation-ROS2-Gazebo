import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import TimerAction

def _as_bool(text):
    """'False' -> False, 'true'/'True'/'1'/'yes'/'on' -> True."""
    return str(text).strip().lower() in ("1", "true", "yes", "on")


def launch_slam(context, *args, **kwargs):
    params_file  = LaunchConfiguration("params_file").perform(context)
    scan_topic   = LaunchConfiguration("scan_topic").perform(context)
    rviz_config  = LaunchConfiguration("rviz_config").perform(context)
    use_sim_time = _as_bool(LaunchConfiguration("use_sim_time").perform(context))
    use_rviz     = _as_bool(LaunchConfiguration("rviz").perform(context))

    print(f"[slam.launch.py] scan={scan_topic} sim_time={use_sim_time} "
          f"params={params_file}", flush=True)

    # Имя ноды ОБЯЗАТЕЛЬНО "slam_toolbox": по нему матчится корневой ключ в yaml.
    # executable async = не блокирует обработку сканов на время апдейта карты.
    slam_node = TimerAction(
        period=3.0,
        actions=[Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[
                params_file,
                {"use_sim_time": use_sim_time,
                 "scan_topic": scan_topic},
            ],
        )]
    )

    actions = [
        LogInfo(msg="[slam.launch.py] Требование: ровно ОДИН издатель TF "
                    "odom->base_footprint (simple_controller ИЛИ noisy_controller "
                    "ИЛИ ekf_filter_node). Проверь: ros2 run tf2_tools view_frames"),
        slam_node,
    ]


    if use_rviz:
        actions.append(Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2_slam",
            output="screen",
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": use_sim_time}],
        ))

    return actions


def generate_launch_description():
    share = get_package_share_directory("bumperbot_slam")

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="True"),
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(share, "config", "slam_toolbox.yaml"),
            description="Параметры slam_toolbox"),
        DeclareLaunchArgument("rviz", default_value="True"),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=os.path.join(share, "rviz", "slam.rviz")),
        OpaqueFunction(function=launch_slam),
    ])

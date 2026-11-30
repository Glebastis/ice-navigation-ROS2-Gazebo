import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(text):
    """'False' -> False, 'true'/'True'/'1'/'yes'/'on' -> True."""
    return str(text).strip().lower() in ("1", "true", "yes", "on")


def launch_ekf(context, *args, **kwargs):
    config = os.path.join(
        get_package_share_directory("bumperbot_localization"),
        "config", "ekf.yaml"
    )

    # Явно читаем аргументы в Python-строки и конвертируем сами.
    # Node(..., parameters=[...]) принимает только реальные bool/int/float/str/dict.
    use_sim_time = _as_bool(LaunchConfiguration("use_sim_time").perform(context))
    publish_tf   = _as_bool(LaunchConfiguration("publish_tf").perform(context))

    print(f"[ekf.launch.py] use_sim_time={use_sim_time} publish_tf={publish_tf}", flush=True)

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            config,
            {"use_sim_time": use_sim_time, "publish_tf": publish_tf},
        ],
    )
    return [ekf_node]


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="True")
    publish_tf_arg = DeclareLaunchArgument(
        "publish_tf", default_value="True",
        description="EKF публикует TF odom->base_footprint. "
                    "С контроллерами запускать как publish_tf:=False.")

    return LaunchDescription([
        use_sim_time_arg,
        publish_tf_arg,
        OpaqueFunction(function=launch_ekf),
    ])

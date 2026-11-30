from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _bridge(name, odom_topic, parent, child, publish_tf, path_topic,
            use_sim_time, every=5):
    return Node(
        package="bumperbot_controller",
        executable="pose_bridge",
        name=name,
        output="screen",
        parameters=[{
            "odom_topic": odom_topic,
            "parent_frame": parent,
            "child_frame": child,
            "publish_tf": publish_tf,
            "path_enable": True,
            "path_topic": path_topic,
            "flatten_2d": True,
            "path_min_step": 0.01,
            "path_max_poses": 5000,
            "path_publish_every": every,
            "use_sim_time": use_sim_time,
        }],
    )


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="True")

    return LaunchDescription([
        use_sim_time_arg,

        # Трейл чистых энкодеров. TF уже даёт simple_controller.
        _bridge("frames_odom", "/bumperbot_controller/odom",
                "odom", "base_footprint", False,
                "/frames/path_base_footprint", use_sim_time),

        # Трейл шумных энкодеров. TF даёт noisy_controller (tf_child_frame).
        _bridge("frames_noisy", "/bumperbot_controller/odom_noisy",
                "odom", "base_footprint_noisy", False,
                "/frames/path_noisy", use_sim_time),

        # Трейл EKF. TF даёт ekf_filter_node (base_link_frame_output).
        _bridge("frames_ekf", "/odometry/filtered",
                "odom", "base_footprint_ekf", False,
                "/frames/path_ekf", use_sim_time),

        # ЗАГЛУШКА SLAM: пока копия EKF, но фрейм отдельный,
        # чтобы конфиг RViz и метрики уже были готовы.
        _bridge("frames_predict", "/odometry/filtered",
                "odom", "base_footprint_predict", True,
                "/frames/path_predict", use_sim_time),

        # Трейл ground truth. TF даёт ground_truth_node (world -> gt).
        _bridge("frames_gt", "/bumperbot_controller/odom_ground_truth",
                "world", "base_footprint_gt", False,
                "/frames/path_gt", use_sim_time),
    ])

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition

import os
import sys
from ament_index_python.packages import get_package_share_directory


def launch_controllers(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_simple_controller = LaunchConfiguration("use_simple_controller")
    use_noisy_controller = LaunchConfiguration("use_noisy_controller")
    use_perturbation = LaunchConfiguration("use_perturbation")

    def as_bool(name):
        return LaunchConfiguration(name).perform(context).strip().lower() in (
            "1", "true", "yes", "on")

    _simple = as_bool("use_simple_controller")
    _perturb = as_bool("use_perturbation")
    _publish_tf = as_bool("publish_tf")
    noisy_child_frame = LaunchConfiguration("noisy_child_frame").perform(context)
    noisy_tf_child_frame = LaunchConfiguration("noisy_tf_child_frame").perform(context)

    if _perturb and not _simple:
        print(
            "[controller.launch.py] WARNING: use_perturbation:=True, но "
            "use_simple_controller:=False — в /cmd_vel никто не публикует, "
            "возмутитель не получит команд.", file=sys.stderr)

    if _publish_tf and noisy_tf_child_frame == "base_footprint":
        print(
            "[controller.launch.py] WARNING: publish_tf:=True и "
            "noisy_tf_child_frame:=base_footprint — TF odom->base_footprint будут "
            "публиковать simple_controller и noisy_controller одновременно. "
            "Оставьте noisy_tf_child_frame:=base_footprint_noisy.", file=sys.stderr)

    wheel_radius = float(LaunchConfiguration("wheel_radius").perform(context))
    wheel_separation = float(LaunchConfiguration("wheel_separation").perform(context))
    wheel_radius_error = float(LaunchConfiguration("wheel_radius_error").perform(context))
    wheel_separation_error = float(LaunchConfiguration("wheel_separation_error").perform(context))
    encoder_noise_std = float(LaunchConfiguration("encoder_noise_std").perform(context))

    nodes = []

    # simple_controller: если возмутитель включён — публикуем в /cmd_vel,
    # иначе сразу в /cmd_vel_raw (обход возмутителя)
    simple_output_topic = "/cmd_vel" if _perturb else "/cmd_vel_raw"

    simple_controller = Node(
        package="bumperbot_controller",
        executable="simple_controller",
        parameters=[
            {"wheel_radius": wheel_radius,
             "wheel_separation": wheel_separation,
             "output_topic": simple_output_topic,
             "publish_tf": _publish_tf,
             "use_sim_time": use_sim_time}],
        condition=IfCondition(use_simple_controller),
    )

    noisy_controller = Node(
        package="bumperbot_controller",
        executable="noisy_controller",
        parameters=[
            {"wheel_radius": wheel_radius + wheel_radius_error,
             "wheel_separation": wheel_separation + wheel_separation_error,
             "encoder_noise_std": encoder_noise_std,
             "publish_tf": _publish_tf,
             # базовый фрейм шумной одометрии: для EKF -> base_footprint
             "child_frame_id": noisy_child_frame,
             "tf_child_frame": noisy_tf_child_frame,
             "use_sim_time": use_sim_time}],
        condition=IfCondition(use_noisy_controller),
    )

    perturbation_node = Node(
        package="bumperbot_controller",
        executable="perturbation_node",
        parameters=[
            os.path.join(
                get_package_share_directory("bumperbot_controller"),
                "config", "perturbation_params.yaml"),
            {"use_sim_time": use_sim_time}],
        condition=IfCondition(use_perturbation),
    )

    ground_truth_node = Node(
        package="bumperbot_controller",
        executable="ground_truth_node",
        parameters=[
            {"model_name": "bumperbot",
             # GT живёт в world, НЕ в odom: odom — это оценка, world — физика Gazebo
             "parent_frame": "world",
             "child_frame": "base_footprint_gt",
             # ВАЖНО: True. При False дерево теряет ветку world->base_footprint_gt,
             # с ней теряется и точка сравнения в RViz / ate_eval.
             "publish_tf": as_bool("gt_publish_tf"),
             # 2D-сравнение: у Gazebo pose канонического link, z = 0.033
             "flat_2d": True,
             # якорь world->odom по реальной позе спавна
             "publish_odom_anchor": False,
             "odom_frame": "odom",
             "anchor_delay_sec": 0.5,
             "use_sim_time": use_sim_time}],
        condition=IfCondition(LaunchConfiguration("use_ground_truth")),
    )

    nodes.append(simple_controller)
    nodes.append(noisy_controller)
    nodes.append(perturbation_node)
    nodes.append(ground_truth_node)

    return nodes


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", default_value="True")

    # Пункт 4: по умолчанию TF публикуют контроллеры, иначе без EKF в RViz пусто.
    publish_tf_arg = DeclareLaunchArgument(
        "publish_tf", default_value="True",
        description="Publish odom->base_footprint TF from controllers. "
                    "Set False when robot_localization EKF publishes the same TF")

    use_simple_controller_arg = DeclareLaunchArgument(
        "use_simple_controller", default_value="True")

    use_noisy_controller_arg = DeclareLaunchArgument(
        "use_noisy_controller", default_value="True")

    use_perturbation_arg = DeclareLaunchArgument(
        "use_perturbation", default_value="False",
        description="Enable perturbation node (cmd_vel -> cmd_vel_raw)")

    use_ground_truth_arg = DeclareLaunchArgument(
        "use_ground_truth", default_value="True",
        description="Publish /bumperbot_controller/odom_ground_truth from /gazebo/model_states")

    gt_publish_tf_arg = DeclareLaunchArgument(
        "gt_publish_tf", default_value="True",
        description="Публиковать TF world->base_footprint_gt из ground_truth_node")

    noisy_child_frame_arg = DeclareLaunchArgument(
        "noisy_child_frame", default_value="base_footprint_noisy",
        description="child_frame_id в сообщении odom_noisy. "
                    "Для EKF: base_footprint (этого требует robot_localization)")

    noisy_tf_child_frame_arg = DeclareLaunchArgument(
        "noisy_tf_child_frame", default_value="base_footprint_noisy",
        description="Имя фрейма в TF для noisy_controller. Не должно совпадать "
                    "с base_footprint (его публикует simple_controller)")

    wheel_radius_arg = DeclareLaunchArgument(
        "wheel_radius", default_value="0.033")

    wheel_separation_arg = DeclareLaunchArgument(
        "wheel_separation", default_value="0.1402")

    wheel_radius_error_arg = DeclareLaunchArgument(
        "wheel_radius_error", default_value="0.005")

    wheel_separation_error_arg = DeclareLaunchArgument(
        "wheel_separation_error", default_value="0.01")

    encoder_noise_std_arg = DeclareLaunchArgument(
        "encoder_noise_std", default_value="0.02")

    return LaunchDescription([
        use_sim_time_arg,
        publish_tf_arg,
        use_simple_controller_arg,
        use_noisy_controller_arg,
        use_perturbation_arg,
        use_ground_truth_arg,
        gt_publish_tf_arg,
        noisy_child_frame_arg,
        noisy_tf_child_frame_arg,
        wheel_radius_arg,
        wheel_separation_arg,
        wheel_radius_error_arg,
        wheel_separation_error_arg,
        encoder_noise_std_arg,
        OpaqueFunction(function=launch_controllers),
    ])

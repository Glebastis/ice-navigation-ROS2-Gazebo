import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bumperbot_description = get_package_share_directory("bumperbot_description")

    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=os.path.join(bumperbot_description, "urdf",
                                   "bumperbot.urdf.xacro"),
        description="Absolute path to robot urdf file")

    world_arg = DeclareLaunchArgument(
        name="world",
        default_value=os.path.join(bumperbot_description, "worlds",
                                   "small_warehouse.world"),
        description="Absolute path to world file")

    mu_wheel_arg = DeclareLaunchArgument(
        "mu_wheel", default_value="50.0",
        description="Трение колёс: 50.0 асфальт / 25.0 мокрый асфальт / 10.0 лёд")

    # --- Точка спавна: свободный проход между стеной (x~0) и стеллажами (x~4.7).
    # Должна СОВПАДАТЬ с tools/run_mode.sh (SPAWN_X/Y/Z/YAW).
    # Проверять tools/world_report.py --x 2.2 --y -5.0 --r 3
    spawn_x_arg = DeclareLaunchArgument("spawn_x", default_value="2.2")
    spawn_y_arg = DeclareLaunchArgument("spawn_y", default_value="-5.0")
    spawn_z_arg = DeclareLaunchArgument(
        "spawn_z", default_value="0.02",
        description="Высота base_footprint; большое значение = удар при падении")
    spawn_yaw_arg = DeclareLaunchArgument(
        "spawn_yaw", default_value="1.5708",
        description="Курс, рад (+1.5708 = вдоль прохода, +y)")

    robot_description = ParameterValue(
        Command(["xacro ", LaunchConfiguration("model"),
                 " mu_wheel:=", LaunchConfiguration("mu_wheel")]),
        value_type=str)

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description,
                     "use_sim_time": True}])

    # GAZEBO_MODEL_PATH приходит из export в package.xml
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory("gazebo_ros"),
                         "launch", "gazebo.launch.py")]),
        launch_arguments={"world": LaunchConfiguration("world")}.items())

    spawn_entity = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="gazebo_ros",
                executable="spawn_entity.py",
                arguments=[
                    "-topic", "robot_description",
                    "-entity", "bumperbot",
                    "-x", LaunchConfiguration("spawn_x"),
                    "-y", LaunchConfiguration("spawn_y"),
                    "-z", LaunchConfiguration("spawn_z"),
                    "-R", "0", "-P", "0",
                    "-Y", LaunchConfiguration("spawn_yaw"),
                    "-timeout", "120",
                ],
                output="screen")
        ])

    return LaunchDescription([
        model_arg, world_arg, mu_wheel_arg,
        spawn_x_arg, spawn_y_arg, spawn_z_arg, spawn_yaw_arg,
        robot_state_publisher_node, gazebo, spawn_entity,
    ])

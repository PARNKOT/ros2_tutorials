from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import (
    get_package_share_directory,
)

import os


def generate_launch_description():

    package_share = get_package_share_directory(
        "tugbot_gz"
    )

    ros_gz_sim_share = get_package_share_directory(
        "ros_gz_sim"
    )

    world_path = os.path.join(
        package_share,
        "worlds",
        "tugbot_warehouse.sdf",
    )

    bridge_config = os.path.join(
        package_share,
        "config",
        "bridge.yaml",
    )

    # Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_sim_share,
                "launch",
                "gz_sim.launch.py",
            )
        ),
        launch_arguments={
            "gz_args": [f'-r "{world_path}" ', LaunchConfiguration("gz_extra_args")],
        }.items(),
    )

    # ROS-Gazebo Bridge
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        output="screen",
        parameters=[
            {
                "config_file": bridge_config,
                "use_sim_time": True,
            }
        ],
    )

    ground_truth_tf = Node(
        package="tugbot_gz",
        executable="ground_truth_tf",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("gz_extra_args", default_value=""),
        gazebo,
        bridge,
        ground_truth_tf,
    ])

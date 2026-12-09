"""Run the restaurant simulation and the RGB-D perception baseline."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    simulation_share = get_package_share_directory("cleaning_simulation")
    venv_python = os.path.join(
        os.environ.get("CLEAN_ROBOT_VENV", ""),
        "bin",
        "python3",
    )

    restaurant = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(simulation_share, "launch", "restaurant.launch.py")
        )
    )
    node_options = {}
    if os.path.isfile(venv_python):
        node_options["prefix"] = [venv_python]

    perception = Node(
        package="cleaning_perception",
        executable="rgbd_target_node",
        name="rgbd_target_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "backend": LaunchConfiguration("perception_backend"),
                "model_path": LaunchConfiguration("model_path"),
                "model_confidence": LaunchConfiguration("model_confidence"),
                "model_device": LaunchConfiguration("model_device"),
            }
        ],
        **node_options,
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("perception_backend", default_value="color"),
            DeclareLaunchArgument("model_path", default_value=""),
            DeclareLaunchArgument("model_confidence", default_value="0.25"),
            DeclareLaunchArgument("model_device", default_value=""),
            restaurant,
            perception,
        ]
    )

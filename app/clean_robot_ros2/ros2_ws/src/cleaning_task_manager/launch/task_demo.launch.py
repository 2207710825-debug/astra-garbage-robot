"""Run simulation, SLAM, Nav2, RGB-D perception, and target approach."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    simulation_share = get_package_share_directory("cleaning_simulation")
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(simulation_share, "launch", "navigation.launch.py")
        )
    )

    venv_python = os.path.join(
        os.environ.get("CLEAN_ROBOT_VENV", ""),
        "bin",
        "python3",
    )
    perception_options = {}
    if os.path.isfile(venv_python):
        perception_options["prefix"] = [venv_python]

    perception = Node(
        package="cleaning_perception",
        executable="rgbd_target_node",
        name="rgbd_target_node",
        output="screen",
        parameters=[{"use_sim_time": True, "backend": "color"}],
        **perception_options,
    )
    coordinator = Node(
        package="cleaning_task_manager",
        executable="target_approach_node",
        name="target_approach_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription([navigation, perception, coordinator])

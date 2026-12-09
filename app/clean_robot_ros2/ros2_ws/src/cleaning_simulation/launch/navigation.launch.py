"""Start restaurant mapping and Nav2 navigation."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description() -> LaunchDescription:
    simulation_share = get_package_share_directory("cleaning_simulation")
    nav2_share = get_package_share_directory("nav2_bringup")
    nav2_params = os.path.join(simulation_share, "config", "nav2.yaml")

    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(simulation_share, "launch", "mapping.launch.py")
        )
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "use_sim_time": "true",
            "autostart": "true",
            "params_file": nav2_params,
            "use_composition": "False",
            "use_respawn": "False",
            "log_level": "info",
        }.items(),
    )

    return LaunchDescription(
        [mapping, TimerAction(period=5.0, actions=[navigation])]
    )

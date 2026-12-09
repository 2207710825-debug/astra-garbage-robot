"""Start the restaurant simulation with online asynchronous SLAM."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description() -> LaunchDescription:
    simulation_share = get_package_share_directory("cleaning_simulation")
    slam_share = get_package_share_directory("slam_toolbox")

    restaurant = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(simulation_share, "launch", "restaurant.launch.py")
        )
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, "launch", "online_async_launch.py")
        ),
        launch_arguments={
            "use_sim_time": "true",
            "autostart": "true",
            "slam_params_file": os.path.join(
                simulation_share, "config", "slam.yaml"
            ),
        }.items(),
    )

    return LaunchDescription([restaurant, slam])

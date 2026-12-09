"""Start the first headless restaurant simulation in Gazebo Harmonic."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    simulation_share = get_package_share_directory("cleaning_simulation")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")
    world_path = os.path.join(simulation_share, "worlds", "restaurant.sdf")
    bridge_config = os.path.join(simulation_share, "config", "bridge.yaml")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": f"-s -r {world_path}",
            "on_exit_shutdown": "true",
        }.items(),
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="restaurant_bridge",
        parameters=[{"config_file": bridge_config, "use_sim_time": True}],
        output="screen",
    )

    rgb_bridge = Node(
        package="ros_gz_image",
        executable="image_bridge",
        name="restaurant_rgb_bridge",
        arguments=["/camera/image"],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    depth_bridge = Node(
        package="ros_gz_image",
        executable="image_bridge",
        name="restaurant_depth_bridge",
        arguments=["/camera/depth_image"],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    static_transforms = [
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="odom_frame_alias",
            arguments=[
                "--x", "0", "--y", "0", "--z", "0",
                "--roll", "0", "--pitch", "0", "--yaw", "0",
                "--frame-id", "odom",
                "--child-frame-id", "cleaning_robot/odom",
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_link_alias",
            arguments=[
                "--x", "0", "--y", "0", "--z", "0",
                "--roll", "0", "--pitch", "0", "--yaw", "0",
                "--frame-id", "cleaning_robot/chassis",
                "--child-frame-id", "base_link",
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_footprint_alias",
            arguments=[
                "--x", "0", "--y", "0", "--z", "0",
                "--roll", "0", "--pitch", "0", "--yaw", "0",
                "--frame-id", "base_link",
                "--child-frame-id", "base_footprint",
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="lidar_static_transform",
            arguments=[
                "--x", "0", "--y", "0", "--z", "0.26",
                "--roll", "0", "--pitch", "0", "--yaw", "0",
                "--frame-id", "cleaning_robot/chassis",
                "--child-frame-id", "cleaning_robot/chassis/lidar",
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="rgbd_static_transform",
            arguments=[
                "--x", "0.33", "--y", "0", "--z", "0.32",
                "--roll", "0", "--pitch", "0", "--yaw", "0",
                "--frame-id", "cleaning_robot/chassis",
                "--child-frame-id", "cleaning_robot/chassis/rgbd_camera",
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="camera_optical_static_transform",
            arguments=[
                "--x", "0", "--y", "0", "--z", "0",
                "--roll", "-1.57079632679",
                "--pitch", "0",
                "--yaw", "-1.57079632679",
                "--frame-id", "cleaning_robot/chassis/rgbd_camera",
                "--child-frame-id", "camera_optical_frame",
            ],
        ),
    ]

    return LaunchDescription(
        [gazebo, bridge, rgb_bridge, depth_bridge, *static_transforms]
    )

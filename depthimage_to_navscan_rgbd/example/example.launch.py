from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="depthimage_to_navscan_rgbd",
                executable="depthimage_to_navscan_rgbd",
                name="depthimage_to_navscan_rgbd_node",
                parameters=[
                    PathJoinSubstitution(
                        [FindPackageShare("depthimage_to_navscan_rgbd"), "example", "example_config.yaml"]
                    )
                ],
            ),
        ]
    )

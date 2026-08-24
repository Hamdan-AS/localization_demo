"""Launch the same demo with the complete-route RViz configuration."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("gps_lidar_sync")
    demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([share, "launch", "demo.launch.py"])),
        launch_arguments={
            "rviz_config": PathJoinSubstitution(
                [share, "rviz", "route_overview.rviz"]),
            "distance_dashboard": "false",
        }.items(),
    )
    return LaunchDescription([demo])

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("gps_lidar_sync")
    rviz_default = PathJoinSubstitution([share, "rviz", "sync.rviz"])
    sync_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([share, "launch", "sync.launch.py"])),
        launch_arguments={
            "use_sim_time": "true",
            "rviz": "true",
            "rviz_config": LaunchConfiguration("rviz_config"),
            "record_derived": "false",
            "log_metrics": "false",
        }.items(),
    )
    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([share, "launch", "localization.launch.py"])),
        launch_arguments={
            "use_sim_time": "true",
            "rviz": "false",
            # Consume the synchronizer's fresh, accepted GPS stream in the
            # combined demo. The dashboard remains on raw /fix below so its
            # per-fix distance display covers every valid vehicle fix.
            "gps_topic": "/sync/fresh_fix",
            "dashboard_gps_topic": "/fix",
            "distance_dashboard": LaunchConfiguration("distance_dashboard"),
            "publish_lidar_tf": "false",
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("rviz_config", default_value=rviz_default),
        # Keep this false for the normal demo so the distance output can run
        # alone in a readable second terminal. It remains available for a
        # compact two-terminal setup.
        DeclareLaunchArgument("distance_dashboard", default_value="false"),
        sync_launch,
        localization_launch,
    ])

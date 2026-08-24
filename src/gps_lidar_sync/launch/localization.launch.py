from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_default = PathJoinSubstitution([
        FindPackageShare("gps_lidar_sync"), "config", "localization_params.yaml"])
    rviz_default = PathJoinSubstitution([
        FindPackageShare("gps_lidar_sync"), "rviz", "sync.rviz"])
    localization = Node(
        package="gps_lidar_sync",
        executable="gps_velocity_localization",
        name="gps_velocity_localization",
        output="screen",
        parameters=[LaunchConfiguration("params_file"), {
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            # The parameter file defaults to /sync/fresh_fix for the combined
            # demo, while a standalone localization launch can use /fix.
            "gps_topic": LaunchConfiguration("gps_topic"),
        }],
    )
    static_lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="localization_lidar_tf",
        output="screen",
        arguments=[
            LaunchConfiguration("lidar_x"),
            LaunchConfiguration("lidar_y"),
            LaunchConfiguration("lidar_z"),
            LaunchConfiguration("lidar_yaw"),
            LaunchConfiguration("lidar_pitch"),
            LaunchConfiguration("lidar_roll"),
            "base_link", "rslidar",
        ],
        condition=IfCondition(LaunchConfiguration("publish_lidar_tf")),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_default],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
    distance_dashboard = Node(
        package="gps_lidar_sync",
        executable="gps_distance_dashboard",
        name="gps_distance_dashboard",
        output="screen",
        parameters=[{
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "gps_topic": LaunchConfiguration("dashboard_gps_topic"),
        }],
        condition=IfCondition(LaunchConfiguration("distance_dashboard")),
    )
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("params_file", default_value=params_default),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("distance_dashboard", default_value="false"),
        DeclareLaunchArgument("gps_topic", default_value="/fix"),
        DeclareLaunchArgument("dashboard_gps_topic", default_value="/fix"),
        DeclareLaunchArgument("publish_lidar_tf", default_value="true"),
        DeclareLaunchArgument("lidar_x", default_value="0.0254"),
        DeclareLaunchArgument("lidar_y", default_value="0.0"),
        DeclareLaunchArgument("lidar_z", default_value="0.0"),
        DeclareLaunchArgument("lidar_yaw", default_value="0.0"),
        DeclareLaunchArgument("lidar_pitch", default_value="0.0"),
        DeclareLaunchArgument("lidar_roll", default_value="0.0"),
        localization,
        static_lidar_tf,
        rviz,
        distance_dashboard,
    ])

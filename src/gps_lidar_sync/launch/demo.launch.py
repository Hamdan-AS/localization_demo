"""Start GPS-LiDAR sync, GPS/velocity localization, the LiDAR TF, and RViz."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.substitutions import FindPackageShare
from lifecycle_msgs.msg import Transition

# LiDAR mounting position relative to base_link (metres, radians).
LIDAR_MOUNT = {
    "lidar_x": "0.0254", "lidar_y": "0.0", "lidar_z": "0.0",
    "lidar_yaw": "0.0", "lidar_pitch": "0.0", "lidar_roll": "0.0",
}


def generate_launch_description():
    share = FindPackageShare("gps_lidar_sync")
    parameters = [
        LaunchConfiguration("params_file"),
        {"use_sim_time": LaunchConfiguration("use_sim_time")},
    ]

    sync_node = LifecycleNode(
        package="gps_lidar_sync", executable="sync_node",
        name="gps_lidar_sync", namespace="",
        output="screen", parameters=parameters)
    localization = Node(
        package="gps_lidar_sync", executable="gps_velocity_localization",
        name="gps_velocity_localization",
        output="screen", parameters=parameters)
    lidar_tf = Node(
        package="tf2_ros", executable="static_transform_publisher",
        name="lidar_tf", output="screen",
        arguments=[*map(LaunchConfiguration, LIDAR_MOUNT), "base_link", "rslidar"])
    rviz = Node(
        package="rviz2", executable="rviz2",
        arguments=["-d", PathJoinSubstitution([share, "rviz", "demo.rviz"])],
        condition=IfCondition(LaunchConfiguration("rviz")))

    # sync_node is a lifecycle node: it does nothing until it has been
    # configured and then activated, so do both automatically at startup.
    def change_state(transition_id):
        return EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(sync_node),
            transition_id=transition_id))

    configure = RegisterEventHandler(OnProcessStart(
        target_action=sync_node,
        on_start=[change_state(Transition.TRANSITION_CONFIGURE)]))
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=sync_node, goal_state="inactive",
        entities=[change_state(Transition.TRANSITION_ACTIVATE)]))

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("params_file", default_value=PathJoinSubstitution(
            [share, "config", "params.yaml"])),
        *[DeclareLaunchArgument(name, default_value=value)
          for name, value in LIDAR_MOUNT.items()],
        # Register the handlers before starting sync_node, or its start event
        # can be missed and the node stays unconfigured.
        configure,
        activate,
        sync_node,
        localization,
        lidar_tf,
        rviz,
    ])

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.substitutions import FindPackageShare
from lifecycle_msgs.msg import Transition


DERIVED_TOPICS = [
    "/fix",
    "/rslidar_points",
    "/vel",
    "/sync/gps_lidar",
    "/sync/metrics",
    "/sync/accepted_lidar",
    "/sync/fresh_fix",
    "/sync/rover_path",
    "/sync/static_reference",
    "/sync/diagnostic_markers",
    "/diagnostics",
    "/tf_static",
]


def generate_launch_description():
    params_default = PathJoinSubstitution(
        [FindPackageShare("gps_lidar_sync"), "config", "sync_params.yaml"])
    rviz_default = PathJoinSubstitution(
        [FindPackageShare("gps_lidar_sync"), "rviz", "sync.rviz"])
    sync_node = LifecycleNode(
        package="gps_lidar_sync",
        executable="sync_node",
        name="gps_lidar_sync",
        namespace="",
        output="screen",
        parameters=[LaunchConfiguration("params_file"), {
            "use_sim_time": LaunchConfiguration("use_sim_time")
        }],
    )
    configure = RegisterEventHandler(OnProcessStart(
        target_action=sync_node,
        on_start=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(sync_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        ))],
    ))
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=sync_node,
        goal_state="inactive",
        entities=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(sync_node),
            transition_id=Transition.TRANSITION_ACTIVATE,
        ))],
    ))
    recorder = ExecuteProcess(
        cmd=["ros2", "bag", "record", "-o", LaunchConfiguration("derived_bag"),
             "--max-cache-size", LaunchConfiguration("record_max_cache_size"),
             "--max-bag-duration", LaunchConfiguration("record_max_bag_duration"),
             *DERIVED_TOPICS],
        output="screen",
        condition=IfCondition(LaunchConfiguration("record_derived")),
    )
    metrics_logger = Node(
        package="gps_lidar_sync",
        executable="metrics_logger",
        name="gps_lidar_metrics_logger",
        output="screen",
        parameters=[{
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "output_csv": LaunchConfiguration("metrics_csv"),
        }],
        condition=IfCondition(LaunchConfiguration("log_metrics")),
    )
    static_lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="provisional_lidar_tf",
        output="screen",
        arguments=[
            LaunchConfiguration("lidar_x"),
            LaunchConfiguration("lidar_y"),
            LaunchConfiguration("lidar_z"),
            LaunchConfiguration("lidar_yaw"),
            LaunchConfiguration("lidar_pitch"),
            LaunchConfiguration("lidar_roll"),
            "base_link",
            "rslidar",
        ],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("params_file", default_value=params_default),
        DeclareLaunchArgument("record_derived", default_value="false"),
        DeclareLaunchArgument("derived_bag", default_value="gps_lidar_sync_derived"),
        DeclareLaunchArgument("record_max_cache_size", default_value="0"),
        DeclareLaunchArgument("record_max_bag_duration", default_value="120"),
        DeclareLaunchArgument("log_metrics", default_value="false"),
        DeclareLaunchArgument("metrics_csv", default_value="/tmp/gps_lidar_sync_metrics.csv"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("rviz_config", default_value=rviz_default),
        DeclareLaunchArgument("lidar_x", default_value="0.0254"),
        DeclareLaunchArgument("lidar_y", default_value="0.0"),
        DeclareLaunchArgument("lidar_z", default_value="0.0"),
        DeclareLaunchArgument("lidar_yaw", default_value="0.0"),
        DeclareLaunchArgument("lidar_pitch", default_value="0.0"),
        DeclareLaunchArgument("lidar_roll", default_value="0.0"),
        # Register lifecycle handlers before starting the node. Otherwise the
        # process-start event can race past the configure handler and leave the
        # synchronization node permanently unconfigured.
        configure,
        activate,
        sync_node,
        static_lidar_tf,
        recorder,
        metrics_logger,
        rviz,
    ])

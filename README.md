# Localization_Demo

A ROS 2 Humble demonstration of causal GPS and LiDAR timestamp association,
GPS-based local ENU positioning, and RViz visualization.

The project does not include recorded bags, exact GPS traces, build output, or
machine-specific logs. Supply your own `sensor_msgs/NavSatFix`,
`sensor_msgs/PointCloud2`, and velocity topics.

## Build

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch gps_lidar_sync demo.launch.py
```

The dashboard's optional static GPS reference is disabled by default. Configure
it at runtime with ROS parameters if your application needs it.

## Privacy

Do not commit ROS bags, CSV exports, screenshots, logs, or real GPS coordinates.
The repository's `.gitignore` excludes common generated and recorded files.

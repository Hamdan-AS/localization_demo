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

This one launch file starts synchronization, localization, the LiDAR transform,
and RViz. In a second terminal, replay a bag with `ros2 bag play <bag> --clock`.

| Argument | Default | Use |
|---|---|---|
| `use_sim_time` | `true` | Set to `false` for live sensors |
| `rviz` | `true` | Set to `false` to run without a display |
| `params_file` | `config/params.yaml` | Parameters for both nodes |
| `lidar_x`, `lidar_y`, `lidar_z`, `lidar_yaw`, `lidar_pitch`, `lidar_roll` | `0.0254`, then `0.0` | LiDAR mounting position on `base_link` |

## Privacy

Do not commit ROS bags, CSV exports, screenshots, logs, or real GPS coordinates.
The repository's `.gitignore` excludes common generated and recorded files.

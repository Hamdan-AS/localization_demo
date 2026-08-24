from setuptools import setup

package_name = "gps_lidar_sync"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", [
            "launch/sync.launch.py", "launch/localization.launch.py",
            "launch/demo.launch.py", "launch/demo_overview.launch.py"]),
        ("share/" + package_name + "/config", [
            "config/sync_params.yaml", "config/localization_params.yaml"]),
        ("share/" + package_name + "/rviz", [
            "rviz/sync.rviz", "rviz/route_overview.rviz"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="user@example.com",
    description="Causal buffered GPS and LiDAR synchronization node.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "sync_node = gps_lidar_sync.sync_node:main",
        "metrics_logger = gps_lidar_sync.metrics_logger:main",
        "plot_sync_metrics = gps_lidar_sync.plot_sync_metrics:main",
        "gps_velocity_localization = gps_lidar_sync.localization_node:main",
        "gps_distance_dashboard = gps_lidar_sync.gps_distance_dashboard:main",
    ]},
)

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
            "launch/demo.launch.py"]),
        ("share/" + package_name + "/config", [
            "config/params.yaml"]),
        ("share/" + package_name + "/rviz", [
            "rviz/demo.rviz"]),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="user@example.com",
    description="Causal buffered GPS and LiDAR synchronization node.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "sync_node = gps_lidar_sync.sync_node:main",
        "gps_velocity_localization = gps_lidar_sync.localization_node:main",
    ]},
)

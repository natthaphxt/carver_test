from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # Get default parameter file
    param_file = os.path.join(
        get_package_share_directory("lidar_localization_ros2"),
        "param",
        "localization.yaml",
    )

    # Localization node
    localization = Node(
        package="lidar_localization_ros2",
        executable="lidar_localization_node",
        name="lidar_localization_node",
        parameters=[param_file],
        remappings=[
            ("cloud", "/lidar/points"),
            ("map", "/map_cloud"),
        ],
        output="screen",
    )

    # REMOVE THIS - DON'T publish static map→base_link
    # map_to_base_tf = Node(...)  # DELETE THIS!

    # Static TF: base_link → velodyne (KEEP THIS)
    velodyne_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["0", "0", "0", "0", "0", "0", "1", "base_link", "velodyne"],
    )

    # Path publisher
    path_pub = Node(
        package="carver_simulation",
        executable="path_pub.py",
        arguments=["/home/natthaphxt/carver_ws/path_waypoints.json"],
        output="screen",
    )

    # Map publisher
    map_pub = Node(
        package="carver_simulation",
        executable="map_pub.py",
        arguments=["/home/natthaphxt/carver_ws/map.pcd"],
        output="screen",
    )

    # RViz
    rviz = Node(package="rviz2", executable="rviz2", output="screen")

    return LaunchDescription(
        [
            localization,  # This will publish map→odom
            velodyne_tf,  # Static base_link→velodyne
            path_pub,
            map_pub,
            rviz,
        ]
    )

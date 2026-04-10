import os

import launch
import launch.actions
import launch.events

import launch_ros
import launch_ros.actions
import launch_ros.events

from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

import lifecycle_msgs.msg

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    ld = launch.LaunchDescription()

    # Launch arguments
    waypoints_file_arg = DeclareLaunchArgument(
        "waypoints_file",
        default_value="path_waypoints.json",
        description="Path to waypoints file",
    )

    map_file_arg = DeclareLaunchArgument(
        "map_file",
        default_value="/home/natthaphxt/carver_ws/map.pcd",
        description="Path to map PCD file",
    )

    # Static transforms
    lidar_tf = launch_ros.actions.Node(
        name="lidar_tf",
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["0", "0", "0", "0", "0", "0", "1", "base_link", "C16_Link"],
    )

    imu_tf = launch_ros.actions.Node(
        name="imu_tf",
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["0", "0", "0", "0", "0", "0", "1", "base_link", "imu_link"],
    )

    # Localization parameters
    localization_param_dir = launch.substitutions.LaunchConfiguration(
        "localization_param_dir",
        default=os.path.join(
            get_package_share_directory("pcl_localization_ros2"),
            "param",
            "localization.yaml",
        ),
    )

    # PCL Localization node
    pcl_localization = launch_ros.actions.LifecycleNode(
        name="pcl_localization",
        namespace="",
        package="pcl_localization_ros2",
        executable="pcl_localization_node",
        parameters=[
            localization_param_dir,
            {'global_map_pcd': LaunchConfiguration('map_file')}  # Add this line
        ],
        remappings=[("/cloud", "/lidar/points")],
        output="screen",
    )

    # Lifecycle transitions
    to_inactive = launch.actions.EmitEvent(
        event=launch_ros.events.lifecycle.ChangeState(
            lifecycle_node_matcher=launch.events.matches_action(pcl_localization),
            transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE,
        )
    )

    from_unconfigured_to_inactive = launch.actions.RegisterEventHandler(
        launch_ros.event_handlers.OnStateTransition(
            target_lifecycle_node=pcl_localization,
            goal_state="unconfigured",
            entities=[
                launch.actions.LogInfo(msg="-- Unconfigured --"),
                launch.actions.EmitEvent(
                    event=launch_ros.events.lifecycle.ChangeState(
                        lifecycle_node_matcher=launch.events.matches_action(
                            pcl_localization
                        ),
                        transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE,
                    )
                ),
            ],
        )
    )

    from_inactive_to_active = launch.actions.RegisterEventHandler(
        launch_ros.event_handlers.OnStateTransition(
            target_lifecycle_node=pcl_localization,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                launch.actions.LogInfo(msg="-- Inactive --"),
                launch.actions.EmitEvent(
                    event=launch_ros.events.lifecycle.ChangeState(
                        lifecycle_node_matcher=launch.events.matches_action(
                            pcl_localization
                        ),
                        transition_id=lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE,
                    )
                ),
            ],
        )
    )

    # Path publisher node
    path_publisher = Node(
        package="carver_simulation",  # Change to your package name
        executable="path_pub.py",
        name="path_publisher",
        output="screen",
        arguments=[LaunchConfiguration("waypoints_file")],
    )

    map_publisher = Node(
        package="carver_simulation",  
        executable="map_pub.py",
        name="map_publisher",
        output="screen",
        arguments=[LaunchConfiguration("map_file")],
    )

    # RViz for visualization
    rviz_config_dir = os.path.join(
        get_package_share_directory("pcl_localization_ros2"),
        "rviz",
        "localization.rviz",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config_dir],
        output="screen",
    )

    # Add all actions
    ld.add_action(waypoints_file_arg)
    ld.add_action(map_file_arg)
    ld.add_action(from_unconfigured_to_inactive)
    ld.add_action(from_inactive_to_active)
    ld.add_action(pcl_localization)
    ld.add_action(lidar_tf)
    ld.add_action(imu_tf)
    ld.add_action(to_inactive)
    ld.add_action(path_publisher)
    ld.add_action(rviz)
    ld.add_action(map_publisher)

    return ld

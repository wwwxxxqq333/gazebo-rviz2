"""Nav2 navigation servers for the multimode Airy simulation.

Differences from ``nav2_bringup/navigation_launch.py``:

  * bt_navigator's ``navigate_to_pose`` action is remapped to
    ``/internal_navigate_to_pose`` so the multimode dispatcher can own the
    public ``/navigate_to_pose`` endpoint.
  * velocity_smoother publishes to ``/nav2_cmd_vel`` instead of ``/cmd_vel``.
  * behavior_server also writes to ``/nav2_cmd_vel`` so nothing but the
    dispatcher publishes ``/cmd_vel``.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    log_level = LaunchConfiguration("log_level")

    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
        "velocity_smoother",
    ]

    nodes = [
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings + [("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings,
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings,
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings + [("cmd_vel", "nav2_cmd_vel")],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            # ROS 2 does not remap an action name as a single rule; rename the
            # five action endpoints so the server appears as
            # /internal_navigate_to_pose while the dispatcher keeps the public
            # /navigate_to_pose name.
            remappings=remappings + [
                ("navigate_to_pose/_action/send_goal",
                 "internal_navigate_to_pose/_action/send_goal"),
                ("navigate_to_pose/_action/cancel_goal",
                 "internal_navigate_to_pose/_action/cancel_goal"),
                ("navigate_to_pose/_action/get_result",
                 "internal_navigate_to_pose/_action/get_result"),
                ("navigate_to_pose/_action/feedback",
                 "internal_navigate_to_pose/_action/feedback"),
                ("navigate_to_pose/_action/status",
                 "internal_navigate_to_pose/_action/status"),
                ("navigate_through_poses/_action/send_goal",
                 "internal_navigate_through_poses/_action/send_goal"),
                ("navigate_through_poses/_action/cancel_goal",
                 "internal_navigate_through_poses/_action/cancel_goal"),
                ("navigate_through_poses/_action/get_result",
                 "internal_navigate_through_poses/_action/get_result"),
                ("navigate_through_poses/_action/feedback",
                 "internal_navigate_through_poses/_action/feedback"),
                ("navigate_through_poses/_action/status",
                 "internal_navigate_through_poses/_action/status"),
            ],
        ),
        Node(
            package="nav2_waypoint_follower",
            executable="waypoint_follower",
            name="waypoint_follower",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings,
        ),
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings + [
                ("cmd_vel", "cmd_vel_nav"),
                ("cmd_vel_smoothed", "nav2_cmd_vel"),
            ],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            arguments=["--ros-args", "--log-level", log_level],
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": autostart,
                "node_names": lifecycle_nodes,
            }],
        ),
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(
                get_package_share_directory("airy_nav"),
                "config", "nav2_airy_params.yaml"),
            description="Nav2 parameter file"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="true",
            description="Use the Gazebo clock"),
        DeclareLaunchArgument(
            "autostart", default_value="true",
            description="Automatically bring up the lifecycle nodes"),
        DeclareLaunchArgument(
            "log_level", default_value="info",
            description="Log level"),
    ] + nodes)

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("manda_description")
    nav2_share = get_package_share_directory("nav2_bringup")

    # ---- URDF ---------------------------------------------------------------
    urdf_file = os.path.join(pkg_share, "urdf", "fwids_vehicle.urdf")
    with open(urdf_file, "r") as f:
        robot_description = f.read()

    controller_yaml = os.path.join(pkg_share, "config", "fwids_controllers_ros2.yaml")
    robot_description = robot_description.replace(
        "config/fwids_controllers_ros2.yaml", controller_yaml)

    # ---- launch arguments ---------------------------------------------------
    use_gui = LaunchConfiguration("use_gui", default="true")

    # ---- Gazebo -------------------------------------------------------------
    world = LaunchConfiguration("world", default=os.path.join(
        pkg_share, "worlds", "obstacle.world"))
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world": world,
            "gui": use_gui,
            "verbose": "true",
        }.items(),
    )

    # ---- robot_state_publisher ----------------------------------------------
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    # ---- kinematic controller -----------------------------------------------
    kinematic_controller = Node(
        package="manda_description",
        executable="fwids_kinematic_controller.py",
        name="fwids_kinematic_controller",
        output="screen",
    )

    # ---- odom -> base_footprint TF bridge -----------------------------------
    odom_tf_publisher = Node(
        package="manda_description",
        executable="odom_tf_publisher.py",
        name="odom_tf_publisher",
        output="screen",
    )

    # ---- spawn robot --------------------------------------------------------
    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_fwids_vehicle",
        output="screen",
        arguments=["-topic", "robot_description",
                   "-entity", "fwids_vehicle",
                   "-x", "0.0", "-y", "0.0", "-z", "0.15"],
    )

    # ---- load controllers ---------------------------------------------------
    load_joint_state_broadcaster = ExecuteProcess(
        cmd=["ros2", "control", "load_controller", "--set-state", "active",
             "joint_state_broadcaster"],
        output="screen",
    )

    steer_names = [
        "front_left_steer_controller", "front_right_steer_controller",
        "rear_left_steer_controller", "rear_right_steer_controller",
    ]
    rotor_names = [
        "front_left_rotor_controller", "front_right_rotor_controller",
        "rear_left_rotor_controller", "rear_right_rotor_controller",
    ]

    steer_loaders = [
        ExecuteProcess(
            cmd=["ros2", "control", "load_controller", "--set-state", "active", n],
            output="screen",
        )
        for n in steer_names
    ]
    rotor_loaders = [
        ExecuteProcess(
            cmd=["ros2", "control", "load_controller", "--set-state", "active", n],
            output="screen",
        )
        for n in rotor_names
    ]

    # ---- Nav2 bringup -------------------------------------------------------
    params_file = os.path.join(pkg_share, "config", "nav2_params.yaml")
    default_map = os.path.normpath(
        os.path.join(pkg_share, "..", "..", "..", "..", "map.yaml"))

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "bringup_launch.py")
        ),
        launch_arguments={
            "map": default_map,
            "params_file": params_file,
            "use_sim_time": "true",
            "slam": "False",
            "use_composition": "False",
        }.items(),
    )

    # ---- RViz with nav2 config ----------------------------------------------
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", os.path.join(nav2_share, "rviz", "nav2_default_view.rviz")],
        parameters=[{"use_sim_time": True}],
    )

    # ---- event chain --------------------------------------------------------
    chain = [
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_entity,
                on_exit=[TimerAction(period=3.0, actions=[load_joint_state_broadcaster])],
            )
        ),
    ]
    prev = load_joint_state_broadcaster
    for sl in steer_loaders:
        chain.append(RegisterEventHandler(
            event_handler=OnProcessExit(target_action=prev, on_exit=[sl])))
        prev = sl
    for rl in rotor_loaders:
        chain.append(RegisterEventHandler(
            event_handler=OnProcessExit(target_action=prev, on_exit=[rl])))
        prev = rl

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_gui", default_value="true",
                description="Launch Gazebo client GUI"),
            DeclareLaunchArgument(
                "world", default_value=os.path.join(pkg_share, "worlds", "obstacle.world"),
                description="Gazebo world file"),
            gazebo,
            robot_state_publisher,
            kinematic_controller,
            odom_tf_publisher,
            spawn_entity,
            nav2_bringup,
            rviz,
        ] + chain
    )

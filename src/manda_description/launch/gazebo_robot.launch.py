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

    # ---- URDF from xacro --------------------------------------------------
    xacro_file = os.path.join(pkg_share, "urdf", "fwids_vehicle.xacro")
    # Use the pre-generated URDF; xacro $find resolution needs the source install
    urdf_file = os.path.join(pkg_share, "urdf", "fwids_vehicle.urdf")
    with open(urdf_file, "r") as f:
        robot_description = f.read()

    # Fix relative config path for ros2_control
    controller_yaml = os.path.join(pkg_share, "config", "fwids_controllers_ros2.yaml")
    robot_description = robot_description.replace(
        "config/fwids_controllers_ros2.yaml", controller_yaml)

    # ---- launch arguments --------------------------------------------------
    use_gui = LaunchConfiguration("use_gui", default="true")
    use_rviz = LaunchConfiguration("use_rviz", default="false")
    world = LaunchConfiguration("world", default=os.path.join(
        pkg_share, "worlds", "empty.world"))

    # ---- Gazebo (official launch from gazebo_ros) -------------------------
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

    # ---- robot_state_publisher ---------------------------------------------
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    # ---- FWIDS kinematic controller (cmd_vel -> 8 actuators) ---------------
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

    # ---- spawn robot in Gazebo ----------------------------------------------
    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_fwids_vehicle",
        output="screen",
        arguments=["-topic", "robot_description",
                   "-entity", "fwids_vehicle",
                   "-x", "0.0", "-y", "0.0", "-z", "0.15"],
    )

    # ---- load controllers via ros2 control (sequential, after spawn) --------
    load_joint_state_broadcaster = ExecuteProcess(
        cmd=["ros2", "control", "load_controller", "--set-state", "active",
             "joint_state_broadcaster"],
        output="screen",
    )

    def make_steer_loader(name):
        return ExecuteProcess(
            cmd=["ros2", "control", "load_controller", "--set-state", "active", name],
            output="screen",
        )

    def make_rotor_loader(name):
        return ExecuteProcess(
            cmd=["ros2", "control", "load_controller", "--set-state", "active", name],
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

    steer_loaders = [make_steer_loader(n) for n in steer_names]
    rotor_loaders = [make_rotor_loader(n) for n in rotor_names]

    # ---- rviz2 --------------------------------------------------------------
    rviz_config = os.path.join(pkg_share, "config", "display.rviz")
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(use_rviz),
    )

    # ---- event chain: spawn -> jstate -> steers -> rotors -------------------
    # Use TimerAction to give controller_manager time to initialize
    chain = [
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_entity,
                on_exit=[TimerAction(period=3.0, actions=[load_joint_state_broadcaster])],
            )
        ),
    ]
    # Chain steer controllers sequentially
    prev = load_joint_state_broadcaster
    for sl in steer_loaders:
        chain.append(
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=prev,
                    on_exit=[sl],
                )
            )
        )
        prev = sl
    # Chain rotor controllers sequentially
    for rl in rotor_loaders:
        chain.append(
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=prev,
                    on_exit=[rl],
                )
            )
        )
        prev = rl

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_gui",
                default_value="true",
                description="Launch Gazebo client GUI",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="false",
                description="Launch RViz2",
            ),
            gazebo,
            robot_state_publisher,
            kinematic_controller,
            odom_tf_publisher,
            spawn_entity,
            rviz,
        ] + chain
    )

"""Airy 96-beam + Nav2/SLAM simulation for the 4W4D vehicle.

This package owns the Airy perception chain, the Nav2 configuration and the
optional SLAM Toolbox mapping launch.  The robot itself (URDF/xacro,
controllers, kinematic node) stays in ``manda_description``.

Chain
-----
Gazebo Classic -> robot_state_publisher -> ros2_control controllers
              -> airy_pointcloud_filter (/rslidar_points
                                        -> /rslidar_points_nav
                                        -> /rslidar_points_clear
                                        -> /scan)
              -> slam_toolbox (slam:=true)  -> /map + map->odom
              -> Nav2 + multimode dispatcher (slam:=false)
              -> RViz2 (airy_mapping.rviz / airy_navigation.rviz)

Modes
-----
slam:=true   SLAM Toolbox online-async mapping.  No AMCL, no Nav2, no
             multimode dispatcher.  /scan drives mapping; map->odom and /map
             come from SLAM Toolbox.  Save the map with map_saver_cli.
slam:=false  AMCL + map_server + Nav2 + multimode dispatcher.  Loads the
             latest SLAM map ``<workspace>/map/manda.yaml`` by default when
             present (otherwise the bundled fishpond map
             ``config/maps/aquaponics_map_new.yaml``), or any map passed with
             ``map:=/path/to/map.yaml``.

The robot spawns at (2.50, 3.50), matching the initial pose seeded into AMCL,
so a single Nav2 goal can be sent right after start-up.
"""

import glob
import os
import re
import shlex
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _resolve_map_yaml(source_yaml):
    """Return a temporary map yaml with the image path made absolute.

    The source map yaml may write ``image: map.pgm`` (same directory as the
    yaml).  map_server in Humble expects an absolute path in the materialised
    yaml, so resolve the image relative to the source yaml directory here.
    """
    source_yaml = os.path.abspath(source_yaml)
    with open(source_yaml, "r") as handle:
        config = yaml.safe_load(handle) or {}
    image = str(config.get("image", ""))
    if image and not os.path.isabs(image):
        image = os.path.join(os.path.dirname(source_yaml), image)
    config["image"] = os.path.abspath(image)
    fd, out_path = tempfile.mkstemp(prefix="airy_map_", suffix=".yaml")
    with os.fdopen(fd, "w") as handle:
        yaml.safe_dump(config, handle, sort_keys=False)
    return out_path


def _default_map_yaml(pkg_share):
    """Return the latest SLAM map under <workspace>/map/manda.yaml.

    Falls back to the bundled fishpond map before the first SLAM save.
    """
    map_dirs = []
    env_dir = os.environ.get("AIRY_MAP_DIR", "").strip()
    if env_dir:
        map_dirs.append(os.path.abspath(env_dir))
    # Installed layout: <workspace>/install/<pkg>/share/<pkg>.
    ws_root = os.path.normpath(
        os.path.join(pkg_share, "..", "..", "..", ".."))
    map_dirs.append(os.path.join(ws_root, "map"))
    map_dirs.append(os.path.join(os.getcwd(), "map"))
    for map_dir in map_dirs:
        candidate = os.path.join(map_dir, "manda.yaml")
        if os.path.isfile(candidate):
            return candidate
    return os.path.join(pkg_share, "config", "maps", "aquaponics_map_new.yaml")


def _materialize_nav2_params(source_yaml, initial_x, initial_y, initial_yaw):
    """Copy nav2 params and override the AMCL initial pose.

    A freshly saved SLAM map may use a different map origin than the
    repository map, so the initial pose is exposed as launch arguments.
    """
    with open(source_yaml, "r") as handle:
        config = yaml.safe_load(handle)
    amcl = config.setdefault("amcl", {}).setdefault("ros__parameters", {})
    amcl["set_initial_pose"] = True
    amcl["always_reset_initial_pose"] = True
    pose = amcl.setdefault("initial_pose", {})
    pose["x"] = float(initial_x)
    pose["y"] = float(initial_y)
    pose["z"] = 0.0
    pose["yaw"] = float(initial_yaw)
    fd, out_path = tempfile.mkstemp(prefix="airy_nav2_params_", suffix=".yaml")
    with os.fdopen(fd, "w") as handle:
        yaml.safe_dump(config, handle, sort_keys=False)
    return out_path


def _as_bool(value):
    return str(value).strip().lower() in ("true", "1", "yes", "on")


def _nvidia_gl_available():
    return os.path.exists("/dev/nvidia0") and bool(
        glob.glob("/usr/lib/x86_64-linux-gnu/libGLX_nvidia.so*")
        or glob.glob("/usr/lib/libGLX_nvidia.so*"))


def _rviz_render_prefix(renderer):
    """Isolate RViz's Qt scaling and graphics-driver settings from its parents."""
    if renderer == "auto":
        renderer = (
            "mesa"
            if _as_bool(os.environ.get("AIRY_RVIZ_DISABLE_NV_OFFLOAD", "0"))
            or not _nvidia_gl_available()
            else "nvidia"
        )
    elif renderer == "nvidia" and not _nvidia_gl_available():
        raise RuntimeError(
            "rviz_renderer:=nvidia requested, but NVIDIA GLX was not found. "
            "Use rviz_renderer:=auto, mesa, or software.")

    command = [
        "env",
        "-u", "QT_SCREEN_SCALE_FACTORS",
        "-u", "QT_DEVICE_PIXEL_RATIO",
        "-u", "__NV_PRIME_RENDER_OFFLOAD",
        "-u", "__NV_PRIME_RENDER_OFFLOAD_PROVIDER",
        "-u", "__GLX_VENDOR_LIBRARY_NAME",
        "-u", "LIBGL_ALWAYS_SOFTWARE",
        "-u", "LIBGL_ALWAYS_INDIRECT",
        "-u", "GALLIUM_DRIVER",
        "-u", "MESA_LOADER_DRIVER_OVERRIDE",
        "QT_QPA_PLATFORM=xcb",
        "QT_ENABLE_HIGHDPI_SCALING=0",
        "QT_AUTO_SCREEN_SCALE_FACTOR=0",
        "QT_SCALE_FACTOR=1",
    ]
    if renderer == "nvidia":
        command.extend([
            "__NV_PRIME_RENDER_OFFLOAD=1",
            "__GLX_VENDOR_LIBRARY_NAME=nvidia",
        ])
    elif renderer == "software":
        command.extend([
            "__GLX_VENDOR_LIBRARY_NAME=mesa",
            "LIBGL_ALWAYS_SOFTWARE=true",
            "GALLIUM_DRIVER=llvmpipe",
        ])
    else:
        command.append("__GLX_VENDOR_LIBRARY_NAME=mesa")
    return shlex.join(command), renderer


def _single_line_description(xml_text):
    """Return the URDF as one line.

    ``gazebo_ros2_control`` re-injects ``robot_description`` as a
    ``--param robot_description:=<xml>`` command line argument, so any
    newline in the description aborts controller_manager start-up.
    """
    without_comments = re.sub(r"<!--.*?-->", "", xml_text, flags=re.S)
    return " ".join(without_comments.split())


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("airy_nav")
    desc_share = get_package_share_directory("manda_description")
    nav2_share = get_package_share_directory("nav2_bringup")

    slam_enabled = _as_bool(LaunchConfiguration("slam").perform(context))

    # ---- robot description (owned by manda_description) --------------------
    urdf_file = os.path.join(desc_share, "urdf", "fwids_vehicle_airy.urdf")
    with open(urdf_file, "r") as handle:
        robot_description = handle.read()

    controller_yaml = os.path.join(
        desc_share, "config", "fwids_controllers_ros2.yaml")
    robot_description = robot_description.replace(
        "config/fwids_controllers_ros2.yaml", controller_yaml)
    robot_description = _single_line_description(robot_description)

    # ---- files owned by this package ---------------------------------------
    nav2_params_src = os.path.join(pkg_share, "config", "nav2_airy_params.yaml")
    slam_params = os.path.join(
        pkg_share, "config", "slam_toolbox_mapping.yaml")
    rviz_config = os.path.join(
        pkg_share, "config",
        "airy_mapping.rviz" if slam_enabled else "airy_navigation.rviz")

    # ---- navigation-mode map / params --------------------------------------
    map_yaml = None
    nav2_params = None
    if not slam_enabled:
        map_source = LaunchConfiguration("map").perform(context)
        print(f"[airy_3d_sim] navigation map: {os.path.abspath(map_source)}")
        map_yaml = _resolve_map_yaml(os.path.abspath(map_source))
        init_x_raw = LaunchConfiguration("initial_x").perform(context).strip()
        init_y_raw = LaunchConfiguration("initial_y").perform(context).strip()
        init_yaw_raw = LaunchConfiguration("initial_yaw").perform(context).strip()
        init_x = float(init_x_raw) if init_x_raw else float(
            LaunchConfiguration("x").perform(context))
        init_y = float(init_y_raw) if init_y_raw else float(
            LaunchConfiguration("y").perform(context))
        init_yaw = float(init_yaw_raw) if init_yaw_raw else 0.0
        nav2_params = _materialize_nav2_params(
            nav2_params_src, init_x, init_y, init_yaw)

    # ---- launch arguments ---------------------------------------------------
    use_gui = LaunchConfiguration("use_gui")
    use_rviz = LaunchConfiguration("use_rviz")
    world = LaunchConfiguration("world")
    x = LaunchConfiguration("x")
    y = LaunchConfiguration("y")

    # ---- Gazebo -------------------------------------------------------------
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("gazebo_ros"),
                "launch",
                "gazebo.launch.py",
            )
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
        parameters=[{"robot_description": robot_description,
                     "use_sim_time": True}],
    )

    # ---- FWIDS kinematic controller (cmd_vel -> 8 actuators) ---------------
    kinematic_controller = Node(
        package="manda_description",
        executable="fwids_kinematic_controller.py",
        name="fwids_kinematic_controller",
        output="screen",
        parameters=[{"use_sim_time": True,
                     "min_turning_radius": 0.50,
                     "steer_tolerance": 0.06}],
    )

    # ---- odom -> base_footprint TF -----------------------------------------
    odom_tf_publisher = Node(
        package="manda_description",
        executable="odom_tf_publisher.py",
        name="odom_tf_publisher",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    # ---- spawn at the test-scene start pose (-1.40, 0) ---------------------
    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_fwids_vehicle",
        output="screen",
        # -package_to_model maps package://manda_description/... to
        # model://manda_description/...; package.xml exports the installed
        # share directory on GAZEBO_MODEL_PATH so Gazebo Classic loads the
        # exact same DAE files that RViz reads through package:// URIs.
        arguments=["-topic", "robot_description",
                   "-entity", "fwids_vehicle",
                   "-package_to_model",
                   "-x", x, "-y", y, "-z", "0.05"],
    )

    # ---- controllers --------------------------------------------------------
    # Give Gazebo enough time to answer load/switch calls; a client-side timeout
    # can retry a successful load and then report a misleading duplicate error.
    def _spawner(name):
        return ExecuteProcess(
            cmd=["ros2", "run", "controller_manager", "spawner", name,
                 "--controller-manager", "/controller_manager",
                 "--controller-manager-timeout", "60",
                 "--service-call-timeout", "60",
                 "--switch-timeout", "60"],
            output="screen",
        )

    load_joint_state_broadcaster = _spawner("joint_state_broadcaster")
    controller_names = [
        "front_left_steer_controller", "front_right_steer_controller",
        "rear_left_steer_controller", "rear_right_steer_controller",
        "front_left_rotor_controller", "front_right_rotor_controller",
        "rear_left_rotor_controller", "rear_right_rotor_controller",
    ]
    controller_loaders = [_spawner(n) for n in controller_names]

    # ---- Airy cloud conditioning -------------------------------------------
    airy_filter = Node(
        package="airy_nav",
        executable="airy_pointcloud_filter.py",
        name="airy_pointcloud_filter",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    # ---- mode-specific stacks ----------------------------------------------
    navigation_actions = []
    if slam_enabled:
        # SLAM Toolbox reads the existing /scan and publishes /map + map->odom.
        # No AMCL, no Nav2 and no multimode dispatcher in mapping mode.
        slam_node = Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[slam_params, {"use_sim_time": True}],
        )
        navigation_actions.append(TimerAction(period=10.0, actions=[slam_node]))
    else:
        # Localisation: map_server + AMCL (standard Nav2 launch).
        # Navigation: local copy that remaps bt_navigator's action to
        # /internal_navigate_to_pose and all Nav2 velocity output to
        # /nav2_cmd_vel, so the multimode dispatcher owns /cmd_vel.
        nav2_localization = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, "launch", "localization_launch.py")
            ),
            launch_arguments={
                "map": map_yaml,
                "params_file": nav2_params,
                "use_sim_time": "true",
                "autostart": "true",
                "use_composition": "False",
            }.items(),
        )
        nav2_navigation = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, "launch", "nav2_navigation.launch.py")
            ),
            launch_arguments={
                "params_file": nav2_params,
                "use_sim_time": "true",
                "autostart": "true",
            }.items(),
        )
        # multimode dispatcher owns the public /navigate_to_pose endpoint.
        dispatcher = Node(
            package="airy_nav",
            executable="airy_multimode_dispatcher.py",
            name="multimode_dispatcher",
            output="screen",
            parameters=[{"use_sim_time": True}],
        )
        # Dispatcher comes up early; it waits for TF and the internal action
        # server before accepting work.
        navigation_actions.append(TimerAction(period=3.0, actions=[dispatcher]))
        # Give Gazebo, TF and the cloud filter time to come up.
        navigation_actions.append(TimerAction(
            period=10.0, actions=[nav2_localization, nav2_navigation]))

    # ---- RViz ---------------------------------------------------------------
    rviz_prefix, selected_renderer = _rviz_render_prefix(
        LaunchConfiguration("rviz_renderer").perform(context))
    print(
        f"[airy_3d_sim] RViz renderer: {selected_renderer}; "
        "Qt backend: xcb; scale: 100%")
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(use_rviz),
        prefix=rviz_prefix,
    )

    # ---- event chain: spawn -> jstate -> 8 controllers ---------------------
    chain = [
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_entity,
                on_exit=[TimerAction(
                    period=3.0,
                    actions=[load_joint_state_broadcaster])],
            )
        ),
    ]
    prev = load_joint_state_broadcaster
    for loader in controller_loaders:
        chain.append(
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=prev,
                    on_exit=[loader],
                )
            )
        )
        prev = loader

    return [
        gazebo,
        robot_state_publisher,
        kinematic_controller,
        odom_tf_publisher,
        spawn_entity,
        airy_filter,
        rviz,
    ] + navigation_actions + chain


def generate_launch_description():
    pkg_share = get_package_share_directory("airy_nav")
    default_map = _default_map_yaml(pkg_share)

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "slam", default_value="false",
                description="true: SLAM Toolbox mapping; "
                            "false: AMCL + map_server + Nav2"),
            DeclareLaunchArgument(
                "map", default_value=default_map,
                description="Navigation map yaml (default: latest "
                            "<workspace>/map/manda.yaml when present, else "
                            "the bundled fishpond map; image path may be "
                            "relative to the yaml directory)"),
            DeclareLaunchArgument(
                "initial_x", default_value="",
                description="AMCL initial x in map frame (default: spawn x; "
                            "applied automatically without 2D Pose Estimate)"),
            DeclareLaunchArgument(
                "initial_y", default_value="",
                description="AMCL initial y in map frame (default: spawn y; "
                            "applied automatically without 2D Pose Estimate)"),
            DeclareLaunchArgument(
                "initial_yaw", default_value="0.0",
                description="AMCL initial yaw in map frame [rad] (auto-applied)"),
            DeclareLaunchArgument(
                "use_gui", default_value="true",
                description="Launch the Gazebo client GUI"),
            DeclareLaunchArgument(
                "use_rviz", default_value="true",
                description="Launch RViz2"),
            DeclareLaunchArgument(
                "rviz_renderer", default_value="auto",
                choices=["auto", "nvidia", "mesa", "software"],
                description="RViz-only OpenGL renderer; software uses llvmpipe"),
            DeclareLaunchArgument(
                "world",
                default_value=os.path.join(
                    pkg_share, "worlds", "aquaponics_map.world"),
                description="Gazebo world file"),
            DeclareLaunchArgument(
                "x", default_value="2.50",
                description="Spawn x in map frame"),
            DeclareLaunchArgument(
                "y", default_value="3.50",
                description="Spawn y in map frame"),
            OpaqueFunction(function=_launch_setup),
        ]
    )

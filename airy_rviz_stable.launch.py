"""Launch Airy SLAM with a separate RViz rendering environment."""

import atexit
from pathlib import Path
import shlex
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


_GRID_CONFIG = """\
Panels:
  - Class: rviz_common/Displays
    Name: Displays
  - Class: rviz_common/Views
    Name: Views
Visualization Manager:
  Class: ""
  Enabled: true
  Value: true
  Global Options:
    Fixed Frame: airy_rviz_grid
    Background Color: 48; 48; 48
    Frame Rate: 20
  Displays:
    - Class: rviz_default_plugins/Grid
      Name: Grid
      Enabled: true
      Value: true
      Reference Frame: <Fixed Frame>
      Plane: XY
      Plane Cell Count: 24
      Cell Size: 0.5
      Color: 165; 165; 165
      Alpha: 0.8
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Name: Grid
      Target Frame: <Fixed Frame>
      Angle: 0.0
      X: 0.0
      Y: 0.0
      Scale: 50.0
      Value: TopDownOrtho (rviz_default_plugins)
Window Geometry:
  Width: 1050
  Height: 750
"""


def _renderer_prefix(renderer):
    # Clear inherited Qt scaling and GL overrides only for RViz.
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
    else:
        command.extend([
            "__GLX_VENDOR_LIBRARY_NAME=mesa",
            "LIBGL_ALWAYS_SOFTWARE=true",
            "GALLIUM_DRIVER=llvmpipe",
        ])
    return shlex.join(command)


def _grid_config():
    directory = TemporaryDirectory(prefix="airy_rviz_grid_")
    atexit.register(directory.cleanup)
    config = Path(directory.name) / "grid.rviz"
    config.write_text(_GRID_CONFIG, encoding="utf-8")
    return config


def _start(context):
    renderer = LaunchConfiguration("renderer").perform(context)
    grid_only = LaunchConfiguration("view").perform(context) == "grid"
    start_sim = LaunchConfiguration("start_sim").perform(context) == "true" and not grid_only
    actions = []

    if grid_only:
        config = _grid_config()
        actions.append(Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="airy_rviz_grid_frame",
            arguments=["--frame-id", "airy_rviz_grid", "--child-frame-id", "airy_rviz_grid_origin"],
        ))
    else:
        share = Path(get_package_share_directory("airy_nav"))
        config = share / "config" / "airy_mapping.rviz"
        if not config.is_file():
            raise FileNotFoundError(f"Airy RViz config not found at {config}")
        if start_sim:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(share / "launch" / "airy_3d_sim.launch.py")),
                launch_arguments={
                    "slam": "true",
                    "use_gui": LaunchConfiguration("use_gui").perform(context),
                    "use_rviz": "false",
                }.items(),
            ))

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_airy",
        arguments=["-d", str(config)],
        parameters=[{"use_sim_time": not grid_only}],
        prefix=_renderer_prefix(renderer),
        output="screen",
    )
    actions.append(LogInfo(msg=f"RViz renderer requested: {renderer}, config: {config}"))
    if not start_sim:
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=rviz,
            on_exit=[EmitEvent(event=Shutdown(reason="RViz closed"))],
        )))
    actions.append(rviz)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("renderer", default_value="nvidia", choices=["nvidia", "software"]),
        DeclareLaunchArgument("view", default_value="mapping", choices=["mapping", "grid"]),
        DeclareLaunchArgument("start_sim", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("use_gui", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=_start),
    ])

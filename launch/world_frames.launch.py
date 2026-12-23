from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# SURA works in NED (north, east, down) and robot_localization in ENU (east, north, up).
# This is the only place where the conversion between both is written.
NED_TO_ENU = {"roll": "3.14159265359", "yaw": "1.57079632679"}
NED_TO_TANK = {"roll": "0.0", "yaw": "3.1416"}


def static_transform(name, child_frame, rotation):
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        output="screen",
        arguments=[
            "--roll", rotation["roll"],
            "--yaw", rotation["yaw"],
            "--frame-id", "world_ned",
            "--child-frame-id", child_frame,
        ],
    )


def launch_setup(context, *args, **kwargs):
    enu_frame = LaunchConfiguration("world_frames_enu").perform(context).strip()
    tank_frame = LaunchConfiguration("world_frames_tank").perform(context).strip()

    nodes = []
    if enu_frame:
        nodes.append(static_transform("world_ned_to_world_enu", enu_frame, NED_TO_ENU))
    if tank_frame:
        nodes.append(static_transform("world_ned_to_cirtesu_tank", tank_frame, NED_TO_TANK))
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            # An empty name leaves that transform out.
            DeclareLaunchArgument("world_frames_enu", default_value="world_enu"),
            DeclareLaunchArgument("world_frames_tank", default_value=""),
            OpaqueFunction(function=launch_setup),
        ]
    )

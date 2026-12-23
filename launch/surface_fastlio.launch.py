import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    robot_namespace = LaunchConfiguration("robot_namespace").perform(context).strip("/")
    if not robot_namespace:
        raise RuntimeError("Launch argument 'robot_namespace' cannot be empty.")

    package_share = get_package_share_directory("sura_localization")
    config_file = os.path.join(package_share, "config", "ekf_surface_fastlio.yaml")

    map_frame = LaunchConfiguration("map_frame")
    publish_tf = LaunchConfiguration("publish_tf")

    base_link_frame = LaunchConfiguration("base_link_frame").perform(context)
    if not base_link_frame:
        base_link_frame = f"{robot_namespace}/base_link"

    map_frame_value = map_frame.perform(context)
    if not map_frame_value:
        map_frame_value = f"{robot_namespace}/map"

    odom_frame_value = LaunchConfiguration("ekf_odom_frame").perform(context)
    if not odom_frame_value:
        odom_frame_value = f"{robot_namespace}/odom"

    world_frame_value = LaunchConfiguration("ekf_world_frame").perform(context)
    if not world_frame_value:
        world_frame_value = map_frame_value

    output_odom_topic = LaunchConfiguration("output_odom_topic").perform(context)
    if not output_odom_topic:
        output_odom_topic = "odometry/filtered_enu"

    output_ned_odom_topic = LaunchConfiguration("output_ned_odom_topic").perform(context)
    if not output_ned_odom_topic:
        output_ned_odom_topic = "odometry/filtered"

    gps_anchor_overrides = {
        "gps_topic": "sensors/gps/fix_rtk",
        "fastlio_map_frame": map_frame_value,
        "position_frame": f"{robot_namespace}/gps_frame",
        "base_frame": base_link_frame,
    }

    return [
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="world_ned_to_world_enu",
            output="screen",
            arguments=[
                "--x", "0.0",
                "--y", "0.0",
                "--z", "0.0",
                "--roll", "3.14159265359",
                "--pitch", "0.0",
                "--yaw", "1.57079632679",
                "--frame-id", "world_ned",
                "--child-frame-id", "world_enu",
            ],
        ),

        Node(
            package="sura_localization",
            executable="rtk_gate",
            name="rtk_gate",
            output="screen",
            parameters=[config_file],
        ),

        # Sin datum: navsat alinea el primer fix RTK (via rtk_gate) con la pose
        # del EKF en ese instante; el rumbo es el yaw de FAST-LIO + yaw_offset.
        # navsat necesita la salida ENU del EKF, no la NED (odometry/filtered).
        Node(
            package="robot_localization",
            executable="navsat_transform_node",
            name="navsat_transform_node",
            output="screen",
            parameters=[config_file],
            remappings=[
                ("gps/fix", "sensors/gps/fix_rtk"),
                ("odometry/filtered", output_odom_topic),
                ("odometry/gps", "sensors/gps/odometry"),
            ],
        ),

        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[config_file],
            remappings=[
                ("odometry/filtered", output_odom_topic),
            ],
        ),

        Node(
            package="sura_sensors",
            executable="gps_anchor_node",
            name="gps_anchor_node",
            output="screen",
            parameters=[config_file, gps_anchor_overrides],
        ),

        Node(
            package="sura_localization",
            executable="enu_to_ned_odometry",
            name="enu_to_ned_odometry",
            output="screen",
            parameters=[
                {
                    "input_topic": output_odom_topic,
                    "output_topic": output_ned_odom_topic,
                    "frame_id": LaunchConfiguration("ned_world_frame"),
                    "child_frame_id": base_link_frame,
                }
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_namespace"),
            DeclareLaunchArgument("map_frame", default_value=""),
            DeclareLaunchArgument("ekf_odom_frame", default_value=""),
            DeclareLaunchArgument("base_link_frame", default_value=""),
            DeclareLaunchArgument("ekf_world_frame", default_value=""),
            DeclareLaunchArgument("publish_tf", default_value="true"),
            # Ya no se usan (navsat no espera datum), pero sura_bringup los pasa.
            DeclareLaunchArgument("datum_latitude", default_value="0.0"),
            DeclareLaunchArgument("datum_longitude", default_value="0.0"),
            DeclareLaunchArgument("datum_heading", default_value="0.0"),

            # EKF output in ENU
            DeclareLaunchArgument(
                "output_odom_topic",
                default_value="odometry/filtered_enu",
            ),

            # Converted output in NED
            DeclareLaunchArgument(
                "output_ned_odom_topic",
                default_value="odometry/filtered",
            ),

            DeclareLaunchArgument(
                "ned_world_frame",
                default_value="world_ned",
            ),

            OpaqueFunction(function=launch_setup),
        ]
    )
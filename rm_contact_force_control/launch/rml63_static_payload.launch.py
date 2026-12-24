"""Fit static payload properties and optionally publish a link6 wrench."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_nodes(context):
    payload_file = Path(LaunchConfiguration("payload_file").perform(context)).expanduser()
    if not payload_file.is_absolute() or not payload_file.parent.is_dir():
        raise ValueError("payload_file must be an absolute path in an existing directory")
    sensor_frame = "rml63_force_sensor"
    origin_text = LaunchConfiguration("sensor_xyz_m").perform(context).strip()
    if origin_text:
        origin = tuple(float(part) for part in origin_text.split())
        if len(origin) != 3 or not all(math.isfinite(value) for value in origin):
            raise ValueError("sensor_xyz_m must contain three finite numbers in metres")
        control_frame = "link6"
        remappings = []
    else:
        # Preserve the measured wrench origin when the sensor-to-flange offset is unknown.
        origin = (0.0, 0.0, 0.0)
        control_frame = sensor_frame
        remappings = [("~/filtered_wrench", "~/calibration_wrench_sensor")]
    x, y, z = (str(value) for value in origin)
    config = Path(get_package_share_directory("rm_contact_force_control")) / "config/contact_force.yaml"
    return [
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="rml63_payload_sensor_axes",
            arguments=[
                "--x", x, "--y", y, "--z", z,
                "--yaw", str(math.pi), "--frame-id", "link6", "--child-frame-id", sensor_frame,
            ],
        ),
        Node(
            package="rm_contact_force_control",
            executable="contact_force_node",
            name="rm_contact_force",
            parameters=[
                str(config),
                {
                    "wrench_topic": "/rm_driver/udp_six_force",
                    "sensor_frame": sensor_frame,
                    "control_frame": control_frame,
                    "gravity_frame": "base_link",
                    "estimate_base_gravity": True,
                    "payload_file": str(payload_file),
                },
            ],
            remappings=remappings,
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "payload_file", description="Absolute path for the validated static payload JSON."),
        DeclareLaunchArgument(
            "sensor_xyz_m", default_value="",
            description="Measured sensor origin in link6, as x y z in metres. "
                        "Leave empty for sensor-frame calibration output only.",
        ),
        OpaqueFunction(function=launch_nodes),
    ])

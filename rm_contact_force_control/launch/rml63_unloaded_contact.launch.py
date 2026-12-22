"""Use the RML63 raw sensor wrench for unloaded compensation in link6."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def pose_argument(context, name):
    text = LaunchConfiguration(name).perform(context)
    values = tuple(float(part) for part in text.split())
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise ValueError(f"{name} must contain three finite numbers separated by spaces")
    return values


def launch_nodes(context):
    x, y, z = pose_argument(context, "sensor_xyz_m")
    roll, pitch, yaw = map(math.radians, pose_argument(context, "sensor_rpy_deg"))
    sensor_frame = "rml63_force_sensor"
    control_frame = "link6"
    config = Path(get_package_share_directory("rm_contact_force_control")) / "config/contact_force.yaml"
    baseline_path = Path(LaunchConfiguration("baseline_file").perform(context)).expanduser()
    if not baseline_path.is_absolute() or not baseline_path.parent.is_dir():
        raise ValueError("baseline_file must be an absolute path in an existing directory")
    return [
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="rml63_force_sensor_tf",
            arguments=[
                "--x", str(x), "--y", str(y), "--z", str(z),
                "--roll", str(roll), "--pitch", str(pitch), "--yaw", str(yaw),
                "--frame-id", control_frame, "--child-frame-id", sensor_frame,
            ],
            output="screen",
        ),
        Node(
            package="rm_contact_force_control",
            executable="contact_force_node",
            name="rm_contact_force",
            parameters=[
                str(config),
                {
                    "input_type": "sixforce",
                    "wrench_topic": "/rm_driver/udp_six_force",
                    "sensor_frame": sensor_frame,
                    "control_frame": control_frame,
                    "gravity_frame": "base_link",
                    "unloaded_baseline": True,
                    "sensor_xyz_rpy": [x, y, z, roll, pitch, yaw],
                    "payload_file": str(baseline_path),
                },
            ],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "sensor_xyz_m",
            description="Measured sensor origin in link6, as three space-separated values in metres.",
        ),
        DeclareLaunchArgument(
            "sensor_rpy_deg",
            default_value="0 0 180",
            description="Sensor orientation relative to link6, as roll pitch yaw in degrees.",
        ),
        DeclareLaunchArgument(
            "baseline_file",
            description="Absolute path for the validated unloaded baseline JSON.",
        ),
        OpaqueFunction(function=launch_nodes),
    ])

"""Use the RML63 controller's external wrench in the flange frame."""

import json
from pathlib import Path
import socket

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_nodes(context):
    baseline = Path(LaunchConfiguration("baseline_file").perform(context)).expanduser()
    if not baseline.is_absolute() or not baseline.parent.is_dir():
        raise ValueError("baseline_file must be an absolute path in an existing directory")
    host = LaunchConfiguration("controller_ip").perform(context)
    port = int(LaunchConfiguration("controller_port").perform(context))
    with socket.create_connection((host, port), timeout=2.0) as connection:
        with connection.makefile("rb") as stream:
            connection.sendall(b'{"command":"get_current_tool_frame"}\r\n')
            tool = json.loads(stream.readline(8192))
    if tool.get("tool_name") != "Arm_Tip" or tool.get("pose") != [0] * 6 or tool.get("payload") != 0:
        raise ValueError("RML63 link6 external wrench requires the zero-offset, zero-payload Arm_Tip")

    config = Path(get_package_share_directory("rm_contact_force_control")) / "config/contact_force.yaml"
    return [
        Node(
            package="rm_contact_force_control",
            executable="contact_force_node",
            name="rm_contact_force",
            parameters=[
                str(config),
                {
                    "wrench_topic": "/rm_driver/udp_six_zero_force",
                    "sensor_frame": "link6",
                    "control_frame": "link6",
                    "gravity_frame": "base_link",
                    "unloaded_baseline": True,
                    "require_arm_tip": True,
                    "payload_file": str(baseline),
                },
            ],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("controller_ip", default_value="192.168.0.18"),
        DeclareLaunchArgument("controller_port", default_value="8080"),
        DeclareLaunchArgument("baseline_file", description="Absolute path for the link6 external-wrench baseline"),
        OpaqueFunction(function=launch_nodes),
    ])

"""Start the RK3588 physical master/slave stack with manual motion services."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_stack(context):
    share = Path(get_package_share_directory("rm_master_slave_teleop"))

    def argument(name):
        return LaunchConfiguration(name).perform(context)

    def file_argument(name, default=None):
        value = argument(name)
        path = Path(value).expanduser() if value else default
        if path is None or not path.is_file():
            raise FileNotFoundError(f"{name} is missing: {path}")
        return str(path.resolve())

    def include(path, arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())

    allow_hardware = argument("allow_hardware_output")
    sync_only = argument("sync_only") == "true"
    if sync_only and allow_hardware == "true":
        raise ValueError("use allow_hardware_output:=false with sync_only:=true")
    bridge_config = file_argument("bridge_config", share / "config/rml63_iii_admittance_50_8.yaml")
    master_config = file_argument("master_config")
    payload_file = file_argument("payload_file")

    bridge = include(share / "launch/rm65_master_slave.launch.py", {
        "robot_model": "rml63_iii_6fb", "output_mode": "canfd_stream",
        "bridge_config": bridge_config, "start_master": "false", "start_rviz": "false",
        "start_feedback_model": "true", "require_physical_master_ready": "true",
        "canfd_abg_enabled": "false", "allow_hardware_output": allow_hardware,
    })
    check = Node(
        package="rm_master_slave_teleop", executable="rm_wait_for_slave_feedback",
        parameters=[{"timeout_s": float(argument("feedback_timeout_s"))}], output="screen",
    )
    wrench = Node(
        package="rm_master_slave_teleop", executable="rm_tool_wrench",
        parameters=[{"payload_file": payload_file, "sensor_xyz_m": [0.0, 0.0, 0.0]}],
        output="screen",
    )
    master = Node(
        package="rm_master_slave_teleop", executable="rm_physical_master",
        parameters=[master_config, {"sync_only": sync_only}], output="screen",
    )

    def feedback_done(event, launch_context):
        if launch_context.is_shutdown:
            return []
        if event.returncode != 0:
            raise RuntimeError("slave feedback check failed; stopping the launch")
        return [wrench, master, LogInfo(msg="Alignment, hardware enable and recording are manual.")]

    def critical_process_exit(event, launch_context):
        if launch_context.is_shutdown:
            return []
        # Keep the bridge and driver alive so the bridge can request a stop on feedback loss.
        get_logger(__name__).error(f"{event.process_name} exited; check the bridge before continuing.")
        return []

    nodes = [
        RegisterEventHandler(OnProcessExit(target_action=check, on_exit=feedback_done)),
        RegisterEventHandler(OnProcessExit(target_action=wrench, on_exit=critical_process_exit)),
        RegisterEventHandler(OnProcessExit(target_action=master, on_exit=critical_process_exit)),
    ]
    if argument("start_driver") == "true":
        driver_config = file_argument("driver_config", share / "config/rml63_iii_driver_rk3588.yaml")
        driver_share = Path(get_package_share_directory("rm_driver"))
        nodes.append(include(driver_share / "launch/rm_driver.launch.py", {
            "arm_type": "63_iii-6fb", "driver_config": driver_config,
        }))
    return nodes + [bridge, check]


def generate_launch_description():
    deployment = Path.home() / "rm_ws/.deployment"
    return LaunchDescription([
        DeclareLaunchArgument("start_driver", default_value="true", choices=["true", "false"],
                              description="Set false to reuse the existing slave driver."),
        DeclareLaunchArgument("driver_config", default_value=""),
        DeclareLaunchArgument("bridge_config", default_value=""),
        DeclareLaunchArgument("master_config",
                              default_value=str(deployment / "rml63_physical_master_site.yaml")),
        DeclareLaunchArgument("payload_file",
                              default_value=str(deployment / "rml63_tool_payload.json")),
        DeclareLaunchArgument("feedback_timeout_s", default_value="25.0"),
        DeclareLaunchArgument("sync_only", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("allow_hardware_output", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=launch_stack),
    ])

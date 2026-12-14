import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory("rm_master_slave_teleop")
    description_share = get_package_share_directory("rm_description")
    moveit_share = get_package_share_directory("rm_65_config")
    model_path = os.path.join(description_share, "urdf", "rm_65.urdf.xacro")
    semantic_path = os.path.join(
        moveit_share, "config", "rm_65_description.srdf"
    )
    config_path = os.path.join(package_share, "config", "rm65_teleop.yaml")
    rviz_path = os.path.join(package_share, "rviz", "rm65_master_slave.rviz")

    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                model_path,
                " link6_type:=Link6_6fb",
            ]
        ),
        value_type=str,
    )
    with open(semantic_path, "r", encoding="utf-8") as semantic_file:
        robot_description_semantic = semantic_file.read()

    output_mode = LaunchConfiguration("output_mode")
    allow_hardware_output = LaunchConfiguration("allow_hardware_output")
    start_rviz = LaunchConfiguration("start_rviz")

    master_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="rm_teleop/master",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "frame_prefix": "master/",
            }
        ],
        remappings=[("joint_states", "/rm_teleop/master/joint_states")],
    )
    bridge = Node(
        package="rm_master_slave_teleop",
        executable="rm_teleop_bridge",
        name="rm_teleop_bridge",
        output="screen",
        parameters=[
            config_path,
            {
                "robot_description": robot_description,
                "robot_description_semantic": robot_description_semantic,
                "output_mode": output_mode,
                "allow_hardware_output": ParameterValue(
                    allow_hardware_output, value_type=bool
                ),
            },
        ],
    )
    master = Node(
        package="rm_master_slave_teleop",
        executable="rm_rviz_joint_master",
        name="rm_rviz_joint_master",
        output="screen",
        parameters=[
            config_path,
            {
                "robot_description": robot_description,
                "robot_description_semantic": robot_description_semantic,
            },
        ],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rm_master_slave_rviz",
        output="screen",
        arguments=["-d", rviz_path],
        condition=IfCondition(start_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "output_mode",
                default_value="dry_run",
                choices=["dry_run", "trajectory_action", "canfd_stream"],
                description="Backend selected by the bridge; dry_run cannot move hardware.",
            ),
            DeclareLaunchArgument(
                "allow_hardware_output",
                default_value="false",
                choices=["true", "false"],
                description="First hardware interlock; service enable is still required.",
            ),
            DeclareLaunchArgument("start_rviz", default_value="true"),
            master_state_publisher,
            bridge,
            master,
            rviz,
        ]
    )

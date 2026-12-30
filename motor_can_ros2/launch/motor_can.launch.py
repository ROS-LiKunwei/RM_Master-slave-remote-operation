from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_motor_can = get_package_share_directory('motor_can_ros2')

    default_config = os.path.join(pkg_motor_can, 'config', 'motor_config.yaml')

    motor_can_node = Node(
        package='motor_can_ros2',
        executable='motor_can_node',
        name='motor_can_node',
        output='screen',
        parameters=[LaunchConfiguration('motor_config')]
    )

    return LaunchDescription([
        DeclareLaunchArgument('motor_config', default_value=default_config),
        motor_can_node
    ])


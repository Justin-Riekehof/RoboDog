"""The command server alone, for the mock backend or the real robot.

ros2 launch robodog_ros robot.launch.py                      # mock, no I/O
ros2 launch robodog_ros robot.launch.py backend:=http        # the real WAVEGO
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("backend", default_value="mock", description="mock | http | sim"),
            DeclareLaunchArgument("host", default_value="192.168.4.1"),
            DeclareLaunchArgument("firmware", default_value="auto"),
            Node(
                package="robodog_ros",
                executable="command_server",
                parameters=[
                    {
                        "backend": LaunchConfiguration("backend"),
                        "host": LaunchConfiguration("host"),
                        "firmware": LaunchConfiguration("firmware"),
                    }
                ],
                output="screen",
            ),
        ]
    )

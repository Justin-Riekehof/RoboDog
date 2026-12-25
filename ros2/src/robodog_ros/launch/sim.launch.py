"""Gazebo arena + the robot + the ROS command server.

ros2 launch robodog_ros sim.launch.py            # with the Gazebo window
ros2 launch robodog_ros sim.launch.py gui:=false # server only (no window)
"""

import os
import re
import tempfile
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robodog.sim.sdf import MODEL_NAME, WORLD_NAME, joint_names, write_world

# A terminal inside a snap-packaged editor (VS Code from the Ubuntu store) hands
# its children the snap's GTK/locale variables, and the Gazebo window then loads
# the snap's old libpthread and dies with "undefined symbol: __libc_pthread_init".
# Dropping those variables for the GUI process is harmless everywhere else.
_SNAP_ENV = re.compile(r"^(SNAP|GTK_|GDK_|GIO_|GSETTINGS|LOCPATH|FONTCONFIG_|XDG_.*_ORIG)")


def _clean_env() -> dict[str, str]:
    return {k: v for k, v in os.environ.items() if not _SNAP_ENV.match(k)}


def generate_launch_description() -> LaunchDescription:
    # Generated on every launch from the kinematics constants, never checked in.
    world = write_world(Path(tempfile.gettempdir()) / "robodog_gz" / "arena.sdf")

    bridge_args = [
        "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        f"/model/{MODEL_NAME}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        f"/model/{MODEL_NAME}/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        f"/model/{MODEL_NAME}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        f"/world/{WORLD_NAME}/model/{MODEL_NAME}/joint_state"
        "@sensor_msgs/msg/JointState[gz.msgs.Model",
    ]
    remaps = [
        (f"/model/{MODEL_NAME}/odometry", "/robodog/odom"),
        (f"/model/{MODEL_NAME}/pose", "/tf"),
        (f"/model/{MODEL_NAME}/cmd_vel", "/robodog/cmd_vel"),
        (f"/world/{WORLD_NAME}/model/{MODEL_NAME}/joint_state", "/robodog/joint_states"),
    ]
    for name in joint_names():
        gz_topic = f"/model/{MODEL_NAME}/joint/{name}/cmd_pos"
        bridge_args.append(f"{gz_topic}@std_msgs/msg/Float64]gz.msgs.Double")
        remaps.append((gz_topic, f"/robodog/joint/{name}/cmd_pos"))

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gui", default_value="true", description="open the Gazebo window"
            ),
            ExecuteProcess(
                cmd=["gz", "sim", "-r", str(world)],
                output="screen",
                env=_clean_env(),
                condition=IfCondition(LaunchConfiguration("gui")),
            ),
            ExecuteProcess(
                cmd=["gz", "sim", "-r", "-s", str(world)],
                output="screen",
                condition=UnlessCondition(LaunchConfiguration("gui")),
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=bridge_args,
                remappings=remaps,
                output="screen",
            ),
            Node(
                package="robodog_ros",
                executable="command_server",
                parameters=[{"backend": "gazebo", "use_sim_time": True}],
                output="screen",
            ),
        ]
    )

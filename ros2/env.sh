# Source this (do not execute): ROS 2 Jazzy, this workspace, and the robodog package.
#   cd ros2 && source env.sh
_here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
[ -f "$_here/install/setup.bash" ] && source "$_here/install/setup.bash"
# robodog is pure Python with a single dependency (PyYAML, which ROS ships), so the
# system interpreter that rclpy needs can import it straight from src/.
export PYTHONPATH="$_here/../src${PYTHONPATH:+:$PYTHONPATH}"
unset _here

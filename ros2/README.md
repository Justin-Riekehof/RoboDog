# RoboDog on ROS 2 (Jazzy) and Gazebo (Harmonic)

Every command of the robot's command set is a ROS 2 action. The goals go through
the same `RobotClient` and `SafetySupervisor` as everything else in this repo;
the ROS node never talks to a backend directly.

## Build once

```bash
cd ros2
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

## Every terminal

```bash
cd ros2 && source env.sh      # ROS, this workspace, and robodog from ../src
```

## Simulation

```bash
ros2 launch robodog_ros sim.launch.py              # Gazebo window + robot + server
ros2 launch robodog_ros sim.launch.py gui:=false   # no window
```

Then, in a second terminal (after `source env.sh`):

```bash
# <move>: forward backward left right forward_left forward_right
#         backward_left backward_right wait
ros2 action send_goal /robodog/forward robodog_interfaces/action/Timed "{duration: 3.0}" --feedback
ros2 action send_goal /robodog/left    robodog_interfaces/action/Timed "{duration: 2.0}"

# the same, generic: name the move in the goal
ros2 action send_goal /robodog/move robodog_interfaces/action/Move "{command: forward_right, duration: 4.0}"

# canned animations: steady_toggle stay_low handshake jump action_a action_b
#                    action_c init_pos middle_pos
ros2 action send_goal /robodog/function robodog_interfaces/action/Function "{mode: handshake}"

# safety
ros2 service call /robodog/estop std_srvs/srv/Trigger     # latches
ros2 service call /robodog/reset std_srvs/srv/Trigger     # clears and re-arms
```

Rules of the road:

- A new goal **preempts** the running one (`success: false, message: preempted`),
  like the firmware's latched drive intent. Cancel (Ctrl-C on `send_goal`) stops.
- Cancel, preempt, E-stop and the end of the duration all end with a stop.
- `duration` must be > 0 and at most 600 s; anything else is aborted with a message.
- Action names are the move names of `robodog.teach.format.MOVES`; `turn` is
  positive to the robot's right there and converted to ROS yaw for you.

Topics (all under `/robodog`): `odom` (nav_msgs/Odometry, from Gazebo),
`joint_states`, `cmd_vel` (written by the node, **not** an input), `joint/<name>/cmd_pos`,
plus `/tf` (odom to base_link) and `/clock`.

## Mock backend or the real robot

```bash
ros2 launch robodog_ros robot.launch.py                       # mock, no I/O
ros2 launch robodog_ros robot.launch.py backend:=http host:=192.168.4.1
```

The same actions then drive the kinematic mock or the real WAVEGO over Wi-Fi. The
`http` path was **not** exercised from ROS: only the mock and Gazebo were. Put the
robot on a stand first, as for every other bring-up (ASSUMPTIONS D10).

## What the Gazebo model is

A *kinematic* twin (ASSUMPTIONS E7): the twelve leg joints follow the ported gait
exactly, the trunk is moved at 0.09 m/s forward and 30 deg/s turn by a velocity
controller and stops at walls and obstacles. It does not walk by foot thrust, so it
says nothing about slip or stability. The world and model are generated at launch
from `robodog.sim` (`src/robodog/sim/sdf.py`), never hand-edited; the arena is a
6 x 6 m walled square with a crate, a low wall, a pillar and a block.

## Layout

```
ros2/src/robodog_interfaces/   Timed, Move, Function action definitions
ros2/src/robodog_ros/          command_server node, sim.launch.py, robot.launch.py
src/robodog/backends/gazebo.py GazeboBackend (pure; talks to a sink, not to rclpy)
src/robodog/sim/sdf.py         SDF generator (model + arena)
```

## Known limits

- The Gazebo window was started on this machine, but nobody has looked at the
  picture yet; everything else was checked through topics and odometry.
- From a terminal inside the snap version of VS Code the launch file strips the
  snap's GTK variables for the GUI process; otherwise `gz sim` dies with
  `undefined symbol: __libc_pthread_init`.

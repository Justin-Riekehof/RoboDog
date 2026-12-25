"""SDF description of the WAVEGO and a small arena, for Gazebo (ROS 2 Jazzy: Harmonic).

Generated, never hand-written, for the same reason the MJCF is: the leg geometry,
hip layout and joint ranges come from `robodog.sim.model`, which in turn reads
`robodog.kinematics.constants`, so Gazebo and MuJoCo cannot drift apart.

**What this model is, and is not (ASSUMPTIONS E7).** It is a *kinematic* twin: the
twelve joints are position-controlled to exactly the angles `leg_joint_angles`
derives from the ported gait, so the legs move as the firmware's would. The trunk
is moved by Gazebo's `VelocityControl` at a fixed speed per drive intent, with
gravity off on every link. It does not walk by thrust from foot contact -- that
would make the result depend on friction and servo tuning nobody has measured.
What it is good for: obstacles, odometry, timing, the whole ROS interface.
Only the trunk collides with obstacles; the feet have no collision shape, so a foot
dipping a millimetre under the floor cannot jam the body. (Collide bitmasks to keep
feet and floor apart were tried and are not honoured by the dartsim plugin: the
robot drove through the arena wall. Obstacles are therefore taller than the
trunk's underside, 80 mm.)
"""

from __future__ import annotations

import math
from pathlib import Path
from xml.sax.saxutils import quoteattr

from robodog.api.types import LegId
from robodog.kinematics.constants import LINKAGE_W
from robodog.kinematics.poses import stand_pose
from robodog.sim.model import (
    _HIPS,
    FOOT_RADIUS,
    JOINT_SUFFIXES,
    LEG_ORDER,
    MM,
    SERVO_FORCE,
    SHANK,
    SHANK_MASS,
    THIGH,
    THIGH_MASS,
    TRUNK_HEIGHT,
    TRUNK_LENGTH,
    TRUNK_MASS,
    TRUNK_WIDTH,
    joint_name,
    leg_joint_angles,
    leg_name,
    roll_joint_range,
)

MODEL_NAME = "robodog"
WORLD_NAME = "robodog_arena"

# PID of the joint position controllers. High P against tiny link inertias with
# gravity off; the servo's real torque limit is enforced as the joint effort.
JOINT_P_GAIN = 40.0
JOINT_D_GAIN = 0.6

# The trunk is moved by a velocity controller, not by what the legs push against,
# so its real 0.4 kg only does harm here: the servos' reaction torques tilt a body
# that light by degrees over a minute's walk. Weighted up, the tilt stays put.
TRUNK_SIM_MASS = 20 * TRUNK_MASS

PITCH_RANGE = (-1.57, 1.57)
KNEE_RANGE = (-2.6, 0.05)


def cmd_pos_topic(leg: LegId, suffix: str) -> str:
    """Gazebo topic a joint's position setpoint (radians, gz.msgs.Double) goes to."""
    return f"/model/{MODEL_NAME}/joint/{joint_name(leg, suffix)}/cmd_pos"


def joint_names() -> list[str]:
    return [joint_name(leg, suffix) for leg in LEG_ORDER for suffix in JOINT_SUFFIXES]


def stand_spawn_height() -> float:
    """Trunk height (m) at which the stand pose's feet just touch the floor."""
    leg = LegId.FRONT_LEFT
    angles = leg_joint_angles(leg, stand_pose()[leg])
    thigh_angle = angles.pitch
    shank_angle = angles.pitch + angles.knee
    side_y = LINKAGE_W * MM
    # Rotation about +y by a maps (0, 0, -L) to (-L sin a, 0, -L cos a).
    z = -(THIGH * MM * math.cos(thigh_angle) + SHANK * MM * math.cos(shank_angle))
    drop = -(side_y * math.sin(angles.roll) + z * math.cos(angles.roll))
    return drop + FOOT_RADIUS * MM


def _inertial(mass: float, size: tuple[float, float, float]) -> str:
    x, y, z = size
    ixx = mass / 12 * (y * y + z * z)
    iyy = mass / 12 * (x * x + z * z)
    izz = mass / 12 * (x * x + y * y)
    return (
        f"<inertial><mass>{mass}</mass><inertia><ixx>{ixx:.3e}</ixx><iyy>{iyy:.3e}</iyy>"
        f"<izz>{izz:.3e}</izz></inertia></inertial>"
    )


def _material(rgba: tuple[float, float, float, float]) -> str:
    color = " ".join(f"{c:g}" for c in rgba)
    return f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>"


def _leg_sdf(leg: LegId) -> str:
    hip_x, hip_y = _HIPS[leg]
    name = leg_name(leg)
    side = 1.0 if hip_y > 0 else -1.0
    off = side * LINKAGE_W * MM
    hx, hy = hip_x * MM, hip_y * MM
    thigh_len, shank_len = THIGH * MM, SHANK * MM
    roll_low, roll_high = roll_joint_range(leg)
    limit = f"<effort>{SERVO_FORCE}</effort><velocity>6.0</velocity>"
    cylinder_pose = f"<pose>0 0 {-thigh_len / 2:.5f} 0 0 0</pose>"
    shank_pose = f"<pose>0 0 {-shank_len / 2:.5f} 0 0 0</pose>"
    blue = (0.25, 0.5, 0.8, 1.0)
    dark = (0.2, 0.4, 0.7, 1.0)
    return f"""
    <link name="{name}_hip">
      <gravity>false</gravity>
      <pose>{hx:.5f} {hy:.5f} 0 0 0 0</pose>
      {_inertial(0.005, (0.016, 0.016, 0.016))}
      <visual name="v"><geometry><sphere><radius>0.008</radius></sphere></geometry>
        {_material((0.3, 0.3, 0.35, 1.0))}</visual>
    </link>
    <link name="{name}_thigh">
      <gravity>false</gravity>
      <pose>{hx:.5f} {hy + off:.5f} 0 0 0 0</pose>
      {_inertial(THIGH_MASS, (0.01, 0.01, thigh_len))}
      <visual name="v">{cylinder_pose}<geometry><cylinder><radius>0.005</radius>
        <length>{thigh_len:.5f}</length></cylinder></geometry>{_material(blue)}</visual>
    </link>
    <link name="{name}_shank">
      <gravity>false</gravity>
      <pose>{hx:.5f} {hy + off:.5f} {-thigh_len:.5f} 0 0 0</pose>
      {_inertial(SHANK_MASS, (0.008, 0.008, shank_len))}
      <visual name="v">{shank_pose}<geometry><cylinder><radius>0.004</radius>
        <length>{shank_len:.5f}</length></cylinder></geometry>{_material(dark)}</visual>
      <visual name="foot_v"><pose>0 0 {-shank_len:.5f} 0 0 0</pose>
        <geometry><sphere><radius>{FOOT_RADIUS * MM:.5f}</radius></sphere></geometry>
        {_material((0.8, 0.2, 0.2, 1.0))}</visual>
    </link>
    <joint name="{joint_name(leg, "roll")}" type="revolute">
      <parent>base_link</parent><child>{name}_hip</child>
      <axis><xyz>1 0 0</xyz><limit><lower>{roll_low:.5f}</lower><upper>{roll_high:.5f}</upper>
        {limit}</limit></axis>
    </joint>
    <joint name="{joint_name(leg, "pitch")}" type="revolute">
      <parent>{name}_hip</parent><child>{name}_thigh</child>
      <axis><xyz>0 1 0</xyz><limit><lower>{PITCH_RANGE[0]}</lower><upper>{PITCH_RANGE[1]}</upper>
        {limit}</limit></axis>
    </joint>
    <joint name="{joint_name(leg, "knee")}" type="revolute">
      <parent>{name}_thigh</parent><child>{name}_shank</child>
      <axis><xyz>0 1 0</xyz><limit><lower>{KNEE_RANGE[0]}</lower><upper>{KNEE_RANGE[1]}</upper>
        {limit}</limit></axis>
    </joint>"""


def _joint_controllers() -> str:
    parts = []
    for leg in LEG_ORDER:
        for suffix in JOINT_SUFFIXES:
            parts.append(
                f"""
    <plugin filename="gz-sim-joint-position-controller-system"
            name="gz::sim::systems::JointPositionController">
      <joint_name>{joint_name(leg, suffix)}</joint_name>
      <topic>{cmd_pos_topic(leg, suffix)}</topic>
      <p_gain>{JOINT_P_GAIN}</p_gain><i_gain>0</i_gain><d_gain>{JOINT_D_GAIN}</d_gain>
    </plugin>"""
            )
    return "".join(parts)


def model_sdf(*, x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> str:
    """The `<model>` element (no `<sdf>` wrapper), placed on the floor at x, y, yaw."""
    length, width, height = TRUNK_LENGTH * MM, TRUNK_WIDTH * MM, TRUNK_HEIGHT * MM
    z = stand_spawn_height()
    legs = "".join(_leg_sdf(leg) for leg in LEG_ORDER)
    return f"""<model name="{MODEL_NAME}">
    <pose>{x:g} {y:g} {z:.5f} 0 0 {yaw:g}</pose>
    <link name="base_link">
      <gravity>false</gravity>
      {_inertial(TRUNK_SIM_MASS, (length, width, height))}
      <visual name="trunk"><geometry><box><size>{length:.5f} {width:.5f} {height:.5f}</size></box>
        </geometry>{_material((0.85, 0.85, 0.88, 1.0))}</visual>
      <visual name="nose"><pose>{length / 2:.5f} 0 {height * 0.1:.5f} 0 0 0</pose>
        <geometry><box><size>0.012 0.05 0.02</size></box></geometry>
        {_material((1.0, 0.55, 0.0, 1.0))}</visual>
      <collision name="trunk_c"><geometry><box><size>{length:.5f} {width:.5f} {height:.5f}</size>
        </box></geometry>
      </collision>
    </link>{legs}

    <plugin filename="gz-sim-velocity-control-system"
            name="gz::sim::systems::VelocityControl"/>
    <plugin filename="gz-sim-odometry-publisher-system"
            name="gz::sim::systems::OdometryPublisher">
      <odom_frame>odom</odom_frame><robot_base_frame>base_link</robot_base_frame>
      <dimensions>2</dimensions><odom_publish_frequency>30</odom_publish_frequency>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system"
            name="gz::sim::systems::JointStatePublisher"/>{_joint_controllers()}
  </model>"""


def _static_box(
    name: str,
    pos: tuple[float, float],
    size: tuple[float, float, float],
    rgba: tuple[float, float, float, float],
    yaw: float = 0.0,
) -> str:
    sx, sy, sz = size
    return f"""
    <model name={quoteattr(name)}>
      <static>true</static>
      <pose>{pos[0]:g} {pos[1]:g} {sz / 2:g} 0 0 {yaw:g}</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx:g} {sy:g} {sz:g}</size></box>
          </geometry></collision>
        <visual name="v"><geometry><box><size>{sx:g} {sy:g} {sz:g}</size></box></geometry>
          {_material(rgba)}</visual>
      </link>
    </model>"""


def _static_cylinder(
    name: str,
    pos: tuple[float, float],
    radius: float,
    length: float,
    rgba: tuple[float, float, float, float],
) -> str:
    return f"""
    <model name={quoteattr(name)}>
      <static>true</static>
      <pose>{pos[0]:g} {pos[1]:g} {length / 2:g} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><cylinder><radius>{radius:g}</radius>
          <length>{length:g}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>{radius:g}</radius>
          <length>{length:g}</length></cylinder></geometry>{_material(rgba)}</visual>
      </link>
    </model>"""


def world_sdf(*, arena: float = 6.0) -> str:
    """A walled square arena with a few obstacles, the robot at its centre.

    `arena` is the inner side length in metres. Obstacles are placed in the
    robot's forward (+x) and left (+y) half so that the first few commands have
    something to be steered around.
    """
    half = arena / 2
    wall_t, wall_h = 0.1, 0.4
    grey = (0.55, 0.55, 0.6, 1.0)
    objects = [
        _static_box(
            "wall_north", (0, half + wall_t / 2), (arena + 2 * wall_t, wall_t, wall_h), grey
        ),
        _static_box(
            "wall_south", (0, -half - wall_t / 2), (arena + 2 * wall_t, wall_t, wall_h), grey
        ),
        _static_box("wall_east", (half + wall_t / 2, 0), (wall_t, arena, wall_h), grey),
        _static_box("wall_west", (-half - wall_t / 2, 0), (wall_t, arena, wall_h), grey),
        _static_box("crate", (1.5, 0.0), (0.3, 0.3, 0.3), (0.75, 0.5, 0.25, 1.0)),
        _static_box("low_wall", (0.5, 1.5), (1.0, 0.1, 0.25), (0.4, 0.6, 0.4, 1.0), yaw=0.3),
        _static_cylinder("pillar", (-1.2, -1.2), 0.15, 0.5, (0.8, 0.3, 0.3, 1.0)),
        _static_box("block", (-1.5, 1.2), (0.4, 0.4, 0.2), (0.3, 0.4, 0.8, 1.0)),
    ]
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{WORLD_NAME}">
    <physics name="1ms" type="dart"><max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <gravity>0 0 -9.81</gravity>
    <scene><ambient>0.5 0.5 0.5 1</ambient><background>0.7 0.8 0.9 1</background></scene>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose><diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular><direction>-0.5 0.2 -0.9</direction></light>
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane>
          </geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane>
          </geometry>{_material((0.35, 0.4, 0.45, 1.0))}</visual>
      </link>
    </model>
    {model_sdf()}
    {"".join(objects)}
  </world>
</sdf>
"""


def write_world(path: str | Path, **kwargs: float) -> Path:
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(world_sdf(**kwargs), encoding="utf-8")
    return destination

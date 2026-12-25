"""GazeboBackend: the ported firmware logic, rendered in Gazebo through a sink.

Like `SimBackend`, this composes `MockBackend` as the command interpreter, so
gait, gestures, poses and function modes exist exactly once. What it adds is an
output side: every tick it hands a `GazeboSink` the twelve joint setpoints the
legs should hold and the body velocity the current drive intent implies. The sink
is whatever talks to Gazebo (the ROS 2 node in `ros2/`), which keeps this module
free of `rclpy` and testable on a machine that has never heard of ROS.

The state it reports is **commanded**, not measured (`is_estimated=True`): the
trunk is moved by a velocity controller rather than by foot thrust, see
`robodog.sim.sdf` and ASSUMPTIONS E7. Where the body actually *is* comes back as
odometry on a ROS topic, not through this class.
"""

from __future__ import annotations

import math
from dataclasses import replace
from typing import Protocol

from robodog.api.types import Capability, Command, RobotState
from robodog.backends.mock import MockBackend
from robodog.errors import BackendError, KinematicsError
from robodog.sim.model import JOINT_SUFFIXES, LEG_ORDER, joint_name, leg_joint_angles

# About 9 cm/s on the real robot (ASSUMPTIONS G5). The turn rate is a nominal
# value between the two stand measurements (42.7 left, 17.9 right deg/s, G4),
# whose asymmetry is a hardware fault (F1) that the twin deliberately lacks.
DEFAULT_FORWARD_SPEED = 0.09
DEFAULT_TURN_RATE_DEG = 30.0


class GazeboSink(Protocol):
    def set_joint_positions(self, positions: dict[str, float]) -> None:
        """Radians per joint, keyed by `robodog.sim.model.joint_name`."""
        ...

    def set_velocity(self, forward: float, yaw_rate: float) -> None:
        """Body-frame m/s and rad/s (ROS convention: positive yaw is left)."""
        ...


class GazeboBackend:
    name = "gazebo"
    capabilities = frozenset(
        {
            Capability.LOCOMOTION,
            Capability.GESTURE,
            Capability.PERIPHERALS,
            Capability.BODY_POSE,
            Capability.LEG_TARGET,
            Capability.JOINT_ANGLES,
            Capability.TELEMETRY,
        }
    )

    def __init__(
        self,
        sink: GazeboSink,
        *,
        forward_speed: float = DEFAULT_FORWARD_SPEED,
        turn_rate_deg: float = DEFAULT_TURN_RATE_DEG,
    ) -> None:
        self._sink = sink
        self._forward_speed = forward_speed
        self._turn_rate = math.radians(turn_rate_deg)
        self._commands = MockBackend()
        self._connected = False
        self._last_joints: dict[str, float] = {}

    # --- lifecycle ---

    def connect(self) -> None:
        self._commands.connect()
        self._connected = True
        self._publish()

    def disconnect(self) -> None:
        if self._connected:
            self._sink.set_velocity(0.0, 0.0)
        self._connected = False
        self._commands.disconnect()

    def _require_connected(self) -> None:
        if not self._connected:
            raise BackendError("gazebo backend is not connected")

    # --- commands and time ---

    def send(self, command: Command) -> None:
        self._require_connected()
        self._commands.send(command)
        self._publish()

    def tick(self, dt: float) -> None:
        self._require_connected()
        self._commands.tick(dt)
        self._publish()

    def _publish(self) -> None:
        state = self._commands.state()
        joints: dict[str, float] = {}
        for leg in LEG_ORDER:
            try:
                angles = leg_joint_angles(leg, state.leg_targets[leg])
            except KinematicsError:
                continue  # outside the simplified leg's reach: hold the last setpoint
            for suffix, value in zip(
                JOINT_SUFFIXES, (angles.roll, angles.pitch, angles.knee), strict=True
            ):
                joints[joint_name(leg, suffix)] = value
        self._last_joints.update(joints)
        self._sink.set_joint_positions(dict(self._last_joints))

        walking = state.busy_until is None
        forward = state.drive.forward if walking else 0
        turn = state.drive.turn if walking else 0
        # Drive.turn is positive to the robot's right; ROS yaw is positive to the left.
        self._sink.set_velocity(forward * self._forward_speed, -turn * self._turn_rate)

    # --- state and safety ---

    def state(self) -> RobotState:
        self._require_connected()
        return replace(self._commands.state(), is_estimated=True)

    def safe_sequence(self) -> None:
        self._require_connected()
        self._commands.safe_sequence()
        self._publish()

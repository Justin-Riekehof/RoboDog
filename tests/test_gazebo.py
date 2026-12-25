"""Gazebo twin: the generated SDF and the backend that feeds it. No Gazebo, no ROS."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from robodog.api.client import RobotClient
from robodog.api.types import Capability, Drive, FunctionMode, LegId
from robodog.backends.gazebo import GazeboBackend
from robodog.sim.model import JOINT_SUFFIXES, LEG_ORDER, joint_name
from robodog.sim.sdf import (
    MODEL_NAME,
    cmd_pos_topic,
    joint_names,
    model_sdf,
    stand_spawn_height,
    world_sdf,
    write_world,
)


class RecordingSink:
    def __init__(self) -> None:
        self.joints: dict[str, float] = {}
        self.velocity = (0.0, 0.0)

    def set_joint_positions(self, positions: dict[str, float]) -> None:
        self.joints = positions

    def set_velocity(self, forward: float, yaw_rate: float) -> None:
        self.velocity = (forward, yaw_rate)


def _client() -> tuple[RobotClient, RecordingSink]:
    sink = RecordingSink()
    client = RobotClient(GazeboBackend(sink), watchdog_timeout=5.0)
    client.connect()
    client.arm()
    return client, sink


def _run(client: RobotClient, seconds: float, dt: float = 0.02) -> None:
    for _ in range(round(seconds / dt)):
        client.tick(dt)
        client.heartbeat()


def test_world_is_wellformed_and_holds_the_robot() -> None:
    root = ET.fromstring(world_sdf())
    models = {m.get("name") for m in root.iter("model")}
    assert MODEL_NAME in models
    assert {"ground", "crate", "wall_north"} <= models


def test_model_has_twelve_joints_with_a_controller_each() -> None:
    root = ET.fromstring(f"<sdf version='1.9'>{model_sdf()}</sdf>")
    joints = {j.get("name") for j in root.iter("joint")}
    assert joints == set(joint_names())
    assert len(joints) == 12
    controlled = {
        p.findtext("joint_name")
        for p in root.iter("plugin")
        if p.get("name", "").endswith("JointPositionController")
    }
    assert controlled == joints


def test_every_joint_has_a_topic_matching_its_controller() -> None:
    root = ET.fromstring(f"<sdf version='1.9'>{model_sdf()}</sdf>")
    topics = {p.findtext("topic") for p in root.iter("plugin") if p.findtext("topic")}
    for leg in LEG_ORDER:
        for suffix in JOINT_SUFFIXES:
            assert cmd_pos_topic(leg, suffix) in topics


def test_spawn_height_puts_the_stand_pose_feet_on_the_floor() -> None:
    # Stand pose is ~95 mm of leg below the hips plus the foot radius.
    assert 0.095 < stand_spawn_height() < 0.115


def test_write_world_creates_the_file(tmp_path: Path) -> None:
    path = write_world(tmp_path / "sub" / "arena.sdf")
    assert path.read_text(encoding="utf-8").startswith("<?xml")


def test_backend_publishes_all_twelve_joints_on_connect() -> None:
    _, sink = _client()
    assert set(sink.joints) == set(joint_names())
    assert sink.velocity == (0.0, 0.0)


def test_forward_drive_gives_forward_velocity_and_stop_gives_none() -> None:
    client, sink = _client()
    client.send(Drive(forward=1, turn=0))
    _run(client, 0.5)
    assert sink.velocity == pytest.approx((0.09, 0.0))
    client.stop()
    assert sink.velocity == (0.0, 0.0)


def test_turn_right_is_negative_yaw_in_ros_convention() -> None:
    client, sink = _client()
    client.send(Drive(forward=0, turn=1))
    forward, yaw = sink.velocity
    assert forward == 0.0
    assert yaw == pytest.approx(-math.radians(30.0))
    client.send(Drive(forward=0, turn=-1))
    assert sink.velocity[1] == pytest.approx(math.radians(30.0))


def test_legs_move_while_walking() -> None:
    client, sink = _client()
    before = dict(sink.joints)
    client.send(Drive(forward=1, turn=0))
    _run(client, 0.3)
    assert sink.joints != before


def test_function_animation_holds_the_body_still() -> None:
    client, sink = _client()
    client.send(Drive(forward=1, turn=0))
    from robodog.api.types import SetFunction

    client.send(SetFunction(FunctionMode.JUMP))
    client.tick(0.02)
    assert sink.velocity == (0.0, 0.0)


def test_estop_stops_the_body_and_crouches() -> None:
    client, sink = _client()
    client.send(Drive(forward=1, turn=0))
    standing = dict(sink.joints)
    client.estop("test")
    assert sink.velocity == (0.0, 0.0)
    assert sink.joints != standing


def test_state_is_flagged_as_commanded_not_measured() -> None:
    client, _ = _client()
    assert client.state().is_estimated is True


def test_capabilities_are_the_mock_set_minus_trim() -> None:
    caps = GazeboBackend(RecordingSink()).capabilities
    assert Capability.LOCOMOTION in caps and Capability.SERVO_TRIM not in caps


def test_joint_name_helper_agrees_with_the_model() -> None:
    assert joint_names()[0] == joint_name(LegId.FRONT_LEFT, "roll")

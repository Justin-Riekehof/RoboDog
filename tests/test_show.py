"""The show page: tricks stay inside the envelope, the stage stays stoppable."""

from __future__ import annotations

import itertools
import json
import math
import threading
import urllib.error
import urllib.request
from collections.abc import Iterator
from typing import Any

import pytest

from robodog.api.client import RobotClient
from robodog.api.types import Drive
from robodog.backends.mock import MockBackend
from robodog.safety.limits import LimitConfig, check_leg_target
from robodog.show.stage import DRIVE_LEASE, ShowError, Stage
from robodog.show.tricks import ENTRY_SECONDS, STAND, TRICKS, Trick, body, entered_from
from robodog.show.webui import ShowServer
from robodog.teach.player import _interpolate_leg
from tests.conftest import FakeClock

MOTIONS = [trick for trick in TRICKS if trick.routine.kind == "motion"]
# Fastest foot in the catalogue, with a little headroom. Raising it is a
# decision about the servos, not a way to make a new trick pass.
MAX_FOOT_SPEED = 130.0


@pytest.fixture
def stage(client: RobotClient, clock: FakeClock) -> Iterator[Stage]:
    client.arm()
    stage = Stage(client, lock=threading.Lock(), realtime=False, clock=clock)
    yield stage
    stage.close()


@pytest.mark.parametrize("trick", MOTIONS, ids=lambda t: t.id)
def test_every_pose_on_the_way_is_inside_the_limits(trick: Trick) -> None:
    """Not just the keyframes: the supervisor sees every interpolated pose."""
    limits = LimitConfig()
    for i in range(math.ceil(trick.routine.duration / 0.02) + 1):
        for leg in STAND:
            target = _interpolate_leg(trick.routine, leg, i * 0.02)
            assert target is not None
            check_leg_target(target, limits)


@pytest.mark.parametrize("trick", MOTIONS, ids=lambda t: t.id)
def test_tricks_are_short_gentle_and_come_home(trick: Trick) -> None:
    frames = trick.routine.keyframes
    assert frames[0].legs == STAND and frames[-1].legs == STAND
    assert trick.routine.duration <= 10.0 and trick.routine.repeat == 1
    for a, b in itertools.pairwise(frames):
        for leg in STAND:
            p, q = a.legs[leg], b.legs[leg]
            mean = math.dist((p.x, p.y, p.z), (q.x, q.y, q.z)) / (b.at - a.at)
            assert mean <= MAX_FOOT_SPEED, f"{trick.id}: {mean:.0f} mm/s"


def test_ids_are_unique() -> None:
    assert len({trick.id for trick in TRICKS}) == len(TRICKS)


def test_a_trick_is_eased_in_from_wherever_the_robot_was_left() -> None:
    routine = MOTIONS[0].routine
    assert entered_from(routine, STAND) is routine
    eased = entered_from(routine, body(80, 80))
    assert eased.keyframes[0].legs == body(80, 80)
    assert eased.keyframes[1].at == ENTRY_SECONDS and eased.keyframes[1].legs == STAND


@pytest.mark.parametrize("trick", TRICKS, ids=lambda t: t.id)
def test_every_trick_plays_and_ends_standing(stage: Stage, trick: Trick) -> None:
    stage.perform(trick.id)
    assert stage.wait()
    state = stage.state()
    assert state["playing"] is None and state["message"] == "Applaus!"
    assert state["pose"]["front_left"] == [16.0, 95.0, 25.0]


def test_only_catalogue_ids_are_accepted(stage: Stage) -> None:
    with pytest.raises(ShowError):
        stage.perform("../patrol")


def test_a_second_trick_is_refused_and_stop_ends_the_first(client: RobotClient) -> None:
    client.arm()
    lock = threading.Lock()
    stage = Stage(client, lock=lock, realtime=False)
    lock.acquire()  # the worker waits here, so the trick is reliably "playing"
    stage.perform("umlaut")
    with pytest.raises(ShowError):
        stage.perform("sitz")
    with pytest.raises(ShowError):
        stage.drive("forward")
    stage.stop()
    lock.release()
    assert stage.wait()
    assert stage.state()["message"] == "Gestoppt."
    stage.close()


def test_a_move_stops_when_nobody_renews_it(
    stage: Stage, client: RobotClient, clock: FakeClock
) -> None:
    stage.drive("forward")
    assert client.state().drive == Drive(1, 0)
    clock.advance(DRIVE_LEASE * 0.9)
    client.heartbeat()
    stage.drive("forward")
    clock.advance(DRIVE_LEASE * 0.9)
    client.heartbeat()
    stage.check_lease()
    assert client.state().drive == Drive(1, 0)
    clock.advance(DRIVE_LEASE * 0.2)
    stage.check_lease()
    assert client.state().drive == Drive(0, 0)


def test_a_trick_ends_a_held_move_first(stage: Stage, client: RobotClient) -> None:
    stage.drive("left")
    stage.perform("nicken")
    assert stage.wait()
    assert client.state().drive == Drive(0, 0) and stage.state()["driving"] is None


def test_an_estop_blocks_everything_until_reset(stage: Stage, client: RobotClient) -> None:
    client.estop("test")
    with pytest.raises(ShowError):
        stage.perform("sitz")
    with pytest.raises(ShowError):
        stage.drive("forward")
    assert stage.state()["estopped"]
    stage.reset()
    stage.perform("sitz")
    assert stage.wait() and stage.state()["message"] == "Applaus!"


# --- over HTTP -----------------------------------------------------------------


@pytest.fixture
def server() -> Iterator[ShowServer]:
    client = RobotClient(MockBackend(), watchdog_timeout=60.0)
    client.connect()
    client.arm()
    server = ShowServer(Stage(client, lock=threading.Lock(), realtime=False))
    server.start()
    yield server
    server.shutdown()


def call(server: ShowServer, path: str, body: object = None, **headers: str) -> tuple[int, Any]:
    data = None if body is None else json.dumps(body).encode()
    request = urllib.request.Request(server.url + path, data=data, headers=headers)
    try:
        with urllib.request.urlopen(request, timeout=5) as response:
            raw, status = response.read(), response.status
    except urllib.error.HTTPError as exc:
        raw, status = exc.read(), exc.code
    return status, json.loads(raw) if path else raw


def test_the_page_and_its_api(server: ShowServer) -> None:
    status, page = call(server, "")
    assert status == 200 and "RoboDög" in page.decode("utf-8")
    assert b"https://" not in page  # works with no internet, loads nothing foreign
    assert len(call(server, "api/tricks")[1]) == len(TRICKS)
    assert call(server, "api/trick", {"id": "sitz"})[0] == 200
    assert server.stage.wait()
    assert call(server, "api/trick", {"id": "nope"})[0] == 409
    assert call(server, "api/stop", {})[0] == 200
    assert call(server, "api/trick", [1])[0] == 400


def test_other_websites_cannot_move_the_robot(server: ShowServer) -> None:
    assert call(server, "api/trick", {"id": "sitz"}, Origin="https://evil.example")[0] == 403
    assert call(server, "api/state", Host="evil.example")[0] == 403
    own = server.url.rstrip("/")
    assert call(server, "api/stop", {}, Origin=own)[0] == 200

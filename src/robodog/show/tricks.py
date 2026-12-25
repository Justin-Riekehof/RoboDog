"""The trick catalogue: short, finite motions that start and end in the stand.

Every trick keeps all four feet where they are and moves the body over them,
except the paw, which is the firmware's own handshake (ASSUMPTIONS B4). Labels
are German because the page's audience is; everything else follows the repo.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

from robodog.api.types import (
    Capability,
    Drive,
    FunctionMode,
    LegId,
    LegTarget,
    SetFunction,
)
from robodog.kinematics.constants import STAND_HEIGHT
from robodog.kinematics.poses import stand_pose
from robodog.teach.format import CommandStep, Keyframe, Routine

Pose = dict[LegId, LegTarget]

# The handshake runs about four seconds and ignores everything meanwhile
# (ASSUMPTIONS B8), so the next trick waits it out with some margin.
HANDSHAKE_SECONDS = 5.0
ENTRY_SECONDS = 0.6
_SAME_POSE_MM = 0.5

_FRONT = (LegId.FRONT_LEFT, LegId.FRONT_RIGHT)
_LEFT = (LegId.FRONT_LEFT, LegId.HIND_LEFT)


@dataclass(frozen=True, slots=True)
class Trick:
    id: str
    label: str
    line: str
    routine: Routine
    preview: Pose

    @property
    def stoppable(self) -> bool:
        """False for a firmware animation, which runs to its end regardless."""
        return self.routine.kind == "motion"


def body(
    front: float = STAND_HEIGHT,
    hind: float = STAND_HEIGHT,
    *,
    shift: float = 0.0,
    sway_front: float = 0.0,
    sway_hind: float = 0.0,
) -> Pose:
    """Body over planted feet: heights, forward shift and sideways sway, in mm.

    The feet stay put, so moving the body one way moves every foot target the
    other way. Positive shift is forward, positive sway is to the robot's left.
    """
    pose: Pose = {}
    for leg, stand in stand_pose().items():
        sway = sway_front if leg in _FRONT else sway_hind
        pose[leg] = LegTarget(
            x=stand.x - shift,
            y=front if leg in _FRONT else hind,
            z=stand.z - sway if leg in _LEFT else stand.z + sway,
        )
    return pose


STAND: Pose = body()


def _motion(name: str, beats: Sequence[tuple[float, Pose]]) -> Routine:
    """Beats are (seconds to get there, pose); stand is added at both ends."""
    frames = [Keyframe(at=0.0, legs=STAND)]
    at = 0.0
    for seconds, pose in (*beats, (0.5, STAND)):
        at = round(at + seconds, 3)
        frames.append(Keyframe(at=at, legs=pose))
    return Routine(
        name=name,
        kind="motion",
        requires=frozenset({Capability.LEG_TARGET}),
        keyframes=tuple(frames),
        source="show",
    )


def _trick(
    id: str, label: str, line: str, preview: Pose, beats: Sequence[tuple[float, Pose]]
) -> Trick:
    return Trick(id, label, line, _motion(id, beats), preview)


_PLAY_BOW = body(80, 100)
_BOW = body(77, 98, shift=-4)
_SIT = body(105, 77, shift=-4)
_NAP = body(76, 76)
_WIGGLE_L = body(84, 100, sway_hind=11)
_WIGGLE_R = body(84, 100, sway_hind=-11)
_DOT = body(82, 82)
_PROUD = body(105, 105)

TRICKS: tuple[Trick, ...] = (
    _trick(
        "umlaut",
        "Das Ä",
        "Zwei Punkte, dann ganz groß",
        _PROUD,
        # Two quick dips are the dots; standing tall is the letter under them.
        [(0.3, _DOT), (0.3, STAND), (0.3, _DOT), (0.3, STAND), (0.6, _PROUD), (0.8, _PROUD)],
    ),
    _trick(
        "popowackeln",
        "Popowackeln",
        "Vorne unten, hinten Party",
        _WIGGLE_L,
        [(0.5, _PLAY_BOW), *[(0.3, _WIGGLE_L), (0.3, _WIGGLE_R)] * 4, (0.3, _PLAY_BOW)],
    ),
    _trick(
        "tanzen",
        "Freudentanz",
        "Links, rechts, Friendos",
        body(86, 100, sway_front=10, sway_hind=10),
        [
            (0.35, pose)
            for pose in (
                body(86, 100, sway_front=10, sway_hind=10),
                STAND,
                body(100, 86, sway_front=-10, sway_hind=-10),
                STAND,
            )
            * 3
        ],
    ),
    Trick(
        "pfote",
        "Pfötchen",
        "Moin! Läuft immer bis zum Ende",
        Routine(
            name="pfote",
            kind="commands",
            requires=frozenset({Capability.LOCOMOTION}),
            steps=(
                CommandStep(0.0, SetFunction(FunctionMode.HANDSHAKE)),
                CommandStep(HANDSHAKE_SECONDS, Drive(0, 0)),
            ),
            source="show",
        ),
        body(100, 88),
    ),
    _trick(
        "verbeugen",
        "Verbeugen",
        "Danke, danke, zu gütig",
        _BOW,
        [(0.8, _BOW), (1.0, _BOW), (0.4, STAND)],
    ),
    _trick("sitz", "Sitz!", "Macht er. Manchmal", _SIT, [(0.8, _SIT), (1.6, _SIT), (0.3, STAND)]),
    _trick(
        "nicken",
        "Ja!",
        "Heftiges Nicken",
        body(102, 95),
        [(0.3, body(84, 95)), (0.3, body(102, 95))] * 3,
    ),
    _trick(
        "nein",
        "Nö!",
        "Kopfschütteln mit allem",
        body(sway_front=11, sway_hind=-8),
        [(0.35, body(sway_front=11, sway_hind=-8)), (0.35, body(sway_front=-11, sway_hind=8))] * 3,
    ),
    _trick(
        "strecken",
        "Strecken",
        "Erst vorne, dann hinten",
        body(78, 104, shift=-10),
        [
            (0.9, body(78, 104, shift=-10)),
            (0.7, body(78, 104, shift=-10)),
            (1.1, body(104, 80, shift=10)),
            (0.7, body(104, 80, shift=10)),
        ],
    ),
    _trick(
        "welle",
        "La Ola",
        "Eine Welle durch den Hund",
        body(104, 82),
        [(0.35, pose) for pose in (body(82, 82), body(104, 82), body(104, 104), body(82, 104)) * 2],
    ),
    _trick(
        "zittern",
        "Bibbern",
        "Wer hat das Fenster auf?",
        body(84, 84, sway_front=4, sway_hind=4),
        [
            (0.4, body(84, 84)),
            *[
                (0.2, body(84, 84, sway_front=4, sway_hind=4)),
                (0.2, body(84, 84, sway_front=-4, sway_hind=-4)),
            ]
            * 5,
        ],
    ),
    _trick(
        "nickerchen",
        "Nickerchen",
        "Kurz die Augen zu",
        _NAP,
        [(1.4, _NAP), *[(0.9, body(80, 80)), (0.9, _NAP)] * 2, (0.6, _NAP)],
    ),
)


def entered_from(routine: Routine, current: Pose) -> Routine:
    """The same motion, eased in from wherever the robot was left.

    A stopped trick leaves the robot mid-pose. Starting the next one at its own
    first keyframe would jump there in a single tick.
    """
    if routine.kind != "motion" or not routine.keyframes:
        return routine
    first = routine.keyframes[0].legs
    distance = max(
        max(abs(current[leg].x - t.x), abs(current[leg].y - t.y), abs(current[leg].z - t.z))
        for leg, t in first.items()
    )
    if distance <= _SAME_POSE_MM:
        return routine
    frames = (
        Keyframe(at=0.0, legs=dict(current)),
        *(Keyframe(at=kf.at + ENTRY_SECONDS, legs=kf.legs) for kf in routine.keyframes),
    )
    return Routine(
        name=routine.name,
        kind="motion",
        requires=routine.requires,
        keyframes=frames,
        source=routine.source,
    )

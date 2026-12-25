"""The stage: performs one trick at a time, or lets a hand hold a drive move.

Everything goes through RobotClient and with it the SafetySupervisor. The
public surface is deliberately tiny -- a trick id, a named move, stop, reset --
because it is what an audience will eventually be allowed to reach.
"""

from __future__ import annotations

import threading
import time
from collections.abc import Callable
from typing import TYPE_CHECKING, Any

from robodog.api.types import Capability, Drive, LegId, RobotState, SafetyState
from robodog.errors import RobodogError
from robodog.show.tricks import TRICKS, Pose, Trick, entered_from
from robodog.teach.format import LEG_IDS_TO_NAMES, MOVES
from robodog.teach.player import play_routine

if TYPE_CHECKING:  # avoids a circular import at runtime
    from robodog.api.client import RobotClient

# A move latches on the robot (ASSUMPTIONS B3/D4), so here it is only leased:
# the page renews while the button is held, and silence stops the robot.
DRIVE_LEASE = 1.0
_WATCH_INTERVAL = 0.1
_LOCK_TIMEOUT = 0.5


class ShowError(RobodogError):
    """The stage cannot do that right now; the message is for the page."""


def pose_json(pose: Pose) -> dict[str, list[float]]:
    return {
        LEG_IDS_TO_NAMES[leg]: [round(t.x, 1), round(t.y, 1), round(t.z, 1)]
        for leg, t in pose.items()
    }


class Stage:
    def __init__(
        self,
        client: RobotClient,
        *,
        lock: threading.Lock,
        tricks: tuple[Trick, ...] = TRICKS,
        realtime: bool = True,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._client = client
        self._robot = lock  # held by whoever talks to the robot
        self._gate = threading.Lock()  # guards the fields below, never held for I/O
        self._tricks = {trick.id: trick for trick in tricks}
        self._realtime = realtime
        self._clock = clock
        self._playing: Trick | None = None
        self._progress = 0.0
        self._message = ""
        self._stop_event = threading.Event()
        self._closed = threading.Event()
        self._driving: str | None = None
        self._drive_until = 0.0
        self._pose: Pose = dict(client.state().leg_targets)
        self._worker: threading.Thread | None = None
        self._watcher: threading.Thread | None = None

    # --- lifecycle ---

    def start(self) -> None:
        self._watcher = threading.Thread(target=self._watch, daemon=True, name="show-drive-lease")
        self._watcher.start()

    def close(self) -> None:
        """End the show with the robot stopped and no thread left driving it."""
        self._closed.set()
        self._stop_event.set()
        if self._worker is not None:
            self._worker.join(timeout=5.0)
        if self._watcher is not None:
            self._watcher.join(timeout=2.0)
        if self._client.safety_state is SafetyState.ARMED:
            self._send_stop()

    def wait(self, timeout: float = 10.0) -> bool:
        """Block until the current trick is over."""
        worker = self._worker
        if worker is None:
            return True
        worker.join(timeout)
        return not worker.is_alive()

    # --- tricks ---

    def available(self, trick: Trick) -> bool:
        return trick.routine.requires <= self._client.capabilities

    def perform(self, trick_id: str) -> str:
        """Start one trick by id. Refused, never queued, while another runs."""
        trick = self._tricks.get(trick_id)
        if trick is None:
            raise ShowError("Diesen Trick kennt er nicht.")
        if not self.available(trick):
            raise ShowError("Das kann die Firmware auf diesem Roboter nicht.")
        self._require_armed()
        with self._gate:
            if self._closed.is_set():
                raise ShowError("Die Show ist vorbei.")
            if self._playing is not None:
                raise ShowError(f"Moment, erst kommt noch: {self._playing.label}")
            self._stop_event.clear()
            self._playing = trick
            self._progress = 0.0
            self._message = trick.line
            self._worker = threading.Thread(
                target=self._play, args=(trick,), daemon=True, name="show-trick"
            )
            self._worker.start()
        return trick.label

    def _play(self, trick: Trick) -> None:
        message = ""
        try:
            with self._robot:
                if self._driving is not None:
                    self._client.stop()
                    self._driving = None
                routine = entered_from(trick.routine, dict(self._client.state().leg_targets))

                def sample(t: float, state: RobotState) -> None:
                    self._progress = t / routine.duration
                    self._pose = dict(state.leg_targets)

                report = play_routine(
                    routine,
                    self._client,
                    tick=self._client.suggested_tick,
                    realtime=self._realtime,
                    # A firmware animation cannot be cut short (ASSUMPTIONS B8);
                    # ending the wait early would only let the next command pile up.
                    should_stop=self._stop_event.is_set if trick.stoppable else None,
                    on_sample=sample,
                    sample_interval=0.0,
                )
                message = "Gestoppt." if report.stopped_early else "Applaus!"
        except RobodogError as exc:
            message = f"Abgebrochen: {exc}"
        finally:
            with self._gate:
                self._playing = None
                self._progress = 0.0
                self._message = message

    # --- driving by hand ---

    def drive(self, move: str) -> str:
        """Hold a move for one lease; call again to renew, 'wait' to stop."""
        if move not in MOVES:
            raise ShowError("Diese Richtung gibt es nicht.")
        if move == "wait":
            return self.stop()
        if Capability.LOCOMOTION not in self._client.capabilities:
            raise ShowError("Laufen kann er hier nicht.")
        self._require_armed()
        if self._playing is not None:
            raise ShowError("Erst der Trick, dann laufen.")
        if self._driving == move:
            self._drive_until = self._clock() + DRIVE_LEASE
            return move
        if not self._robot.acquire(timeout=_LOCK_TIMEOUT):
            raise ShowError("Der Hund ist gerade beschäftigt.")
        try:
            if self._playing is not None or self._closed.is_set():
                raise ShowError("Erst der Trick, dann laufen.")
            # Recorded before sending: a request that times out may still have
            # reached the robot, and then the lease has to stop it.
            self._driving = move
            self._drive_until = self._clock() + DRIVE_LEASE
            forward, turn = MOVES[move]
            self._client.send(Drive(forward=forward, turn=turn))
        finally:
            self._robot.release()
        return move

    def check_lease(self) -> None:
        """Stop a move nobody renewed. A failed stop is retried next time."""
        if self._driving is not None and self._clock() > self._drive_until:
            self._send_stop()

    def _watch(self) -> None:
        while not self._closed.wait(_WATCH_INTERVAL):
            self.check_lease()

    # --- stop and reset ---

    def stop(self) -> str:
        with self._gate:
            playing = self._playing
            if playing is not None:
                self._stop_event.set()
        if playing is not None:
            return "Stopp!" if playing.stoppable else "Das Pfötchen läuft noch zu Ende."
        if not self._send_stop():
            raise ShowError("STOPP KAM NICHT AN. Notfalls Netzschalter!")
        return "Steht."

    def _send_stop(self) -> bool:
        if not self._robot.acquire(timeout=_LOCK_TIMEOUT):
            return False
        try:
            self._client.stop()
            self._driving = None
        except RobodogError:
            return False
        finally:
            self._robot.release()
        return True

    def reset(self) -> str:
        """Release a latched E-stop. Always a deliberate click, never implied."""
        if self._client.safety_state is SafetyState.ESTOPPED:
            with self._robot:
                self._client.reset()
                self._client.arm()
                self._driving = None
        return "Wieder bereit."

    def _require_armed(self) -> None:
        if self._client.safety_state is not SafetyState.ARMED:
            raise ShowError("Not-Halt ist aktiv. Erst freigeben.")

    # --- what the page draws ---

    def catalogue(self) -> list[dict[str, Any]]:
        return [
            {
                "id": trick.id,
                "label": trick.label,
                "line": trick.line,
                "available": self.available(trick),
                "preview": pose_json(trick.preview),
            }
            for trick in self._tricks.values()
        ]

    def state(self) -> dict[str, Any]:
        playing = self._playing
        if playing is None and self._robot.acquire(blocking=False):
            try:
                self._pose = dict(self._client.state().leg_targets)
            finally:
                self._robot.release()
        return {
            "backend": self._client.backend_name,
            "playing": playing.id if playing is not None else None,
            "progress": round(self._progress, 3),
            "message": self._message,
            "driving": self._driving,
            "estopped": self._client.safety_state is SafetyState.ESTOPPED,
            "reason": self._client.estop_reason,
            "pose": pose_json({leg: self._pose[leg] for leg in LegId}),
        }

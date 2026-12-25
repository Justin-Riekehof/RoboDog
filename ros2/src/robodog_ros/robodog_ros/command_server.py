"""Action servers for the RoboDog command set, in front of one RobotClient.

Every drive move is an action of its own (`/robodog/forward`, `/robodog/left`,
...) taking a duration, plus the generic `/robodog/move` that names the move in
the goal, and `/robodog/function` for the canned animations. All of them reach
the robot through `RobotClient`, so the safety supervisor gates a ROS goal
exactly as it gates a keyframe from a file: nothing here talks to a backend.

Semantics worth knowing:
- A new goal **preempts** the running one (the firmware latches the last drive
  intent too), which ends with `success=False, message="preempted"`.
- Cancel, preempt, E-stop and a finished duration all end in a stop.
- `/robodog/estop` latches; `/robodog/reset` clears it and re-arms.
"""

from __future__ import annotations

import threading
from collections.abc import Callable
from typing import Any

import rclpy
from geometry_msgs.msg import Twist
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from robodog_interfaces.action import Function, Move, Timed
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from robodog.api.client import RobotClient
from robodog.api.types import Drive, FunctionMode, SafetyState
from robodog.backends.base import Backend
from robodog.backends.gazebo import GazeboBackend
from robodog.backends.mock import _FUNCTION_DURATIONS
from robodog.cli import make_backend
from robodog.errors import RobodogError
from robodog.sim.sdf import joint_names
from robodog.teach.format import MAX_MOVE_SECONDS, MOVES

POLL = 0.05  # seconds between checks while a move runs
FEEDBACK_EVERY = 0.2
DEFAULT_SETTLE = 0.5  # animations the mock does not time: just let them start


class RosSink:
    """What `GazeboBackend` writes to: joint setpoints and a body velocity."""

    def __init__(self, node: Node) -> None:
        self._joints = {
            name: node.create_publisher(Float64, f"/robodog/joint/{name}/cmd_pos", 10)
            for name in joint_names()
        }
        self._twist = node.create_publisher(Twist, "/robodog/cmd_vel", 10)

    def set_joint_positions(self, positions: dict[str, float]) -> None:
        for name, value in positions.items():
            self._joints[name].publish(Float64(data=value))

    def set_velocity(self, forward: float, yaw_rate: float) -> None:
        msg = Twist()
        msg.linear.x = forward
        msg.angular.z = yaw_rate
        self._twist.publish(msg)


class CommandServer(Node):
    def __init__(self) -> None:
        super().__init__("robodog")
        self.declare_parameter("backend", "gazebo")
        self.declare_parameter("host", "192.168.4.1")
        self.declare_parameter("firmware", "auto")
        self.declare_parameter("forward_speed", 0.09)
        self.declare_parameter("turn_rate_deg", 30.0)

        self._lock = threading.Lock()
        self._token: object | None = None
        group = ReentrantCallbackGroup()

        backend = self._make_backend()
        self._client = RobotClient(backend)
        self._client.connect()
        self._client.arm()
        self.get_logger().info(
            f"backend {self._client.backend_name!r}, watchdog "
            f"{self._client.watchdog_timeout:.2f}s, tick {self._client.suggested_tick:.2f}s"
        )

        self._servers: list[ActionServer] = []
        for move in MOVES:
            self._add_server(Timed, f"/robodog/{move}", self._timed_executor(move), group)
        self._add_server(Move, "/robodog/move", self._execute_move, group)
        self._add_server(Function, "/robodog/function", self._execute_function, group)
        self.create_service(Trigger, "/robodog/estop", self._on_estop, callback_group=group)
        self.create_service(Trigger, "/robodog/reset", self._on_reset, callback_group=group)

        self._last_tick = self.get_clock().now()
        self.create_timer(self._client.suggested_tick, self._on_tick, callback_group=group)

    # --- setup ---

    def _make_backend(self) -> Backend:
        name = str(self.get_parameter("backend").value)
        if name == "gazebo":
            return GazeboBackend(
                RosSink(self),
                forward_speed=float(self.get_parameter("forward_speed").value),
                turn_rate_deg=float(self.get_parameter("turn_rate_deg").value),
            )
        return make_backend(
            name,
            host=str(self.get_parameter("host").value),
            firmware=str(self.get_parameter("firmware").value),
        )

    def _add_server(
        self, action_type: Any, name: str, execute: Callable[[Any], Any], group: Any
    ) -> None:
        self._servers.append(
            ActionServer(
                self,
                action_type,
                name,
                execute_callback=execute,
                goal_callback=lambda _goal: GoalResponse.ACCEPT,
                cancel_callback=lambda _handle: CancelResponse.ACCEPT,
                callback_group=group,
            )
        )

    # --- time ---

    def _on_tick(self) -> None:
        now = self.get_clock().now()
        dt = (now - self._last_tick).nanoseconds / 1e9
        self._last_tick = now
        if dt <= 0:
            return
        with self._lock:
            if self._client.safety_state is not SafetyState.ARMED:
                return
            try:
                # The node's own loop is the application loop the watchdog
                # exists for: if it stops ticking, this feed stops too.
                self._client.heartbeat()
                self._client.tick(dt)
            except RobodogError as exc:
                self.get_logger().error(f"tick failed: {exc}")

    def _sleep(self, seconds: float) -> None:
        self.get_clock().sleep_for(Duration(seconds=seconds))

    # --- actions ---

    def _timed_executor(self, move: str) -> Callable[[Any], Any]:
        def execute(goal_handle: Any) -> Any:
            return self._run(goal_handle, Timed, move, float(goal_handle.request.duration))

        return execute

    def _execute_move(self, goal_handle: Any) -> Any:
        request = goal_handle.request
        move = str(request.command)
        if move not in MOVES:
            return self._finish(
                goal_handle, Move, False, f"unknown move {move!r} (valid: {', '.join(MOVES)})", 0.0
            )
        return self._run(goal_handle, Move, move, float(request.duration))

    def _drive_for(self, move: str) -> Drive:
        forward, turn = MOVES[move]
        return Drive(forward=forward, turn=turn)

    def _run(self, goal_handle: Any, action_type: Any, move: str, duration: float) -> Any:
        if not 0 < duration <= MAX_MOVE_SECONDS:
            return self._finish(
                goal_handle,
                action_type,
                False,
                f"duration must be > 0 and <= {MAX_MOVE_SECONDS:g} s, got {duration:g}",
                0.0,
            )
        token = object()
        started = self.get_clock().now()
        try:
            with self._lock:
                self._token = token  # from here on, any older goal sees itself preempted
                self._client.send(self._drive_for(move))
        except RobodogError as exc:
            return self._finish(goal_handle, action_type, False, str(exc), 0.0)

        elapsed = 0.0
        next_feedback = 0.0
        while elapsed < duration:
            self._sleep(min(POLL, duration - elapsed))
            elapsed = (self.get_clock().now() - started).nanoseconds / 1e9
            if self._token is not token:
                return self._finish(goal_handle, action_type, False, "preempted", elapsed)
            if goal_handle.is_cancel_requested:
                self._stop(token)
                goal_handle.canceled()
                return self._result(action_type, False, "canceled", elapsed)
            if self._client.safety_state is not SafetyState.ARMED:
                reason = self._client.estop_reason or self._client.safety_state.name
                return self._finish(goal_handle, action_type, False, f"stopped: {reason}", elapsed)
            if elapsed >= next_feedback:
                next_feedback = elapsed + FEEDBACK_EVERY
                feedback = action_type.Feedback()
                feedback.elapsed = float(elapsed)
                feedback.remaining = float(max(duration - elapsed, 0.0))
                feedback.safety_state = self._client.safety_state.name
                goal_handle.publish_feedback(feedback)

        self._stop(token)
        goal_handle.succeed()
        return self._result(action_type, True, "done", elapsed)

    def _execute_function(self, goal_handle: Any) -> Any:
        name = str(goal_handle.request.mode).lower()
        try:
            mode = FunctionMode[name.upper()]
        except KeyError:
            valid = ", ".join(m.name.lower() for m in FunctionMode)
            return self._finish(
                goal_handle, Function, False, f"unknown mode {name!r} ({valid})", 0.0
            )
        token = object()
        try:
            with self._lock:
                self._token = token
                self._client.set_function(mode)
        except RobodogError as exc:
            return self._finish(goal_handle, Function, False, str(exc), 0.0)
        settle = _FUNCTION_DURATIONS.get(mode, DEFAULT_SETTLE)
        self._sleep(settle)
        goal_handle.succeed()
        return self._result(Function, True, "done", settle)

    # --- helpers ---

    def _stop(self, token: object) -> None:
        """Stand still, unless a newer goal has taken over in the meantime."""
        with self._lock:
            if self._token is not token or self._client.safety_state is not SafetyState.ARMED:
                return
            try:
                self._client.stop()
            except RobodogError as exc:
                self.get_logger().error(f"stop failed: {exc}")

    def _result(self, action_type: Any, success: bool, message: str, elapsed: float) -> Any:
        result = action_type.Result()
        result.success = success
        result.message = message
        result.elapsed = float(elapsed)
        return result

    def _finish(
        self, goal_handle: Any, action_type: Any, success: bool, message: str, elapsed: float
    ) -> Any:
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        self.get_logger().info(f"goal ended: {message}")
        return self._result(action_type, success, message, elapsed)

    # --- services ---

    def _on_estop(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        with self._lock:
            self._client.estop("ros service")
        self.get_logger().warning("E-STOP latched")
        response.success = True
        response.message = "e-stop latched; call /robodog/reset to continue"
        return response

    def _on_reset(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        with self._lock:
            try:
                self._client.reset()
                self._client.arm()
            except RobodogError as exc:
                response.success = False
                response.message = str(exc)
                return response
        response.success = True
        response.message = "armed"
        return response

    def shutdown(self) -> None:
        with self._lock:
            try:
                if self._client.safety_state is SafetyState.ARMED:
                    self._client.stop()
            except RobodogError:
                pass
            self._client.disconnect()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = CommandServer()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

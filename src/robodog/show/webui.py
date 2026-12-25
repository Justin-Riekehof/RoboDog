"""Serves the show page. Loopback only, and only to itself.

The page is German for its audience. It is a thin terminal like the teach page:
it posts a trick id or a held move and draws the pose the stage reports.
"""

from __future__ import annotations

import json
import threading
from collections.abc import Callable
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib import resources
from typing import Any
from urllib.parse import urlsplit

from robodog.errors import RobodogError
from robodog.show.stage import Stage

_MAX_BODY = 1024


class ShowServer:
    def __init__(self, stage: Stage, *, port: int = 0) -> None:
        self.stage = stage
        self._quit = threading.Event()
        self._httpd = ThreadingHTTPServer(("127.0.0.1", port), _make_handler(self))
        self._thread: threading.Thread | None = None

    @property
    def port(self) -> int:
        return int(self._httpd.server_address[1])

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.port}/"

    def start(self) -> str:
        self.stage.start()
        self._thread = threading.Thread(
            target=self._httpd.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True
        )
        self._thread.start()
        return self.url

    def wait(self) -> None:
        while not self._quit.wait(0.2):
            pass

    def shutdown(self) -> None:
        self._quit.set()
        self.stage.close()
        self._httpd.shutdown()
        self._httpd.server_close()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def act(self, action: str, body: dict[str, Any]) -> tuple[int, dict[str, Any]]:
        try:
            match action:
                case "trick":
                    message = self.stage.perform(str(body.get("id")))
                case "drive":
                    message = self.stage.drive(str(body.get("move")))
                case "stop":
                    message = self.stage.stop()
                case "reset":
                    message = self.stage.reset()
                case "quit":
                    self._quit.set()
                    message = "Vorhang zu."
                case _:
                    return 404, {"ok": False, "message": "not found"}
        except RobodogError as exc:
            return 409, {"ok": False, "message": str(exc)}
        return 200, {"ok": True, "message": message}


def _make_handler(server: ShowServer) -> type[BaseHTTPRequestHandler]:
    page = resources.files("robodog.show").joinpath("ui.html").read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args: object) -> None:
            pass  # keep the operator's console for the tool's own messages

        def _send(self, status: int, content_type: str, body: bytes) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, status: int, payload: object) -> None:
            self._send(status, "application/json", json.dumps(payload).encode("utf-8"))

        def _is_own_page(self) -> bool:
            """Any website open in the same browser can reach loopback. The Host
            check stops DNS rebinding, the Origin check a cross-site POST."""
            own = {f"127.0.0.1:{server.port}", f"localhost:{server.port}"}
            origin = self.headers.get("Origin")
            return self.headers.get("Host") in own and (
                origin is None or urlsplit(origin).netloc in own
            )

        def do_GET(self) -> None:
            path = self.path.split("?", 1)[0]
            if not self._is_own_page():
                self._json(403, {"ok": False, "message": "forbidden"})
            elif path == "/":
                self._send(200, "text/html; charset=utf-8", page)
            elif path == "/api/tricks":
                self._json(200, server.stage.catalogue())
            elif path == "/api/state":
                self._json(200, server.stage.state())
            else:
                self._json(404, {"ok": False, "message": "not found"})

        def do_POST(self) -> None:
            if not self._is_own_page():
                self._json(403, {"ok": False, "message": "forbidden"})
                return
            try:
                length = int(self.headers.get("Content-Length") or 0)
                if not 0 <= length <= _MAX_BODY:
                    raise ValueError("body too large")
                body = json.loads(self.rfile.read(length) or b"{}")
                if not isinstance(body, dict):
                    raise ValueError("body must be a JSON object")
            except ValueError as exc:
                self._json(400, {"ok": False, "message": f"bad request: {exc}"})
                return
            self._json(*server.act(self.path.removeprefix("/api/"), body))

    return Handler


def serve_show(
    stage: Stage, *, port: int = 0, open_browser: bool = True, say: Callable[[str], None] = print
) -> int:
    """Run the show until the page's quit button or Ctrl-C."""
    server = ShowServer(stage, port=port)
    say(f"show page: {server.start()}")
    say("quit from the page or with Ctrl-C; either one stops the robot")
    if open_browser:
        import webbrowser

        webbrowser.open(server.url)
    try:
        server.wait()
    except KeyboardInterrupt:
        say("")
    finally:
        server.shutdown()
    return 0

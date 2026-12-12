"""Meta Quest teleoperation through the Quest Browser (WebXR). Nothing is installed on the headset.

The bridge is both a viewer (it publishes the scene to the headset) and a
device (it receives controller poses). Forward the port over USB with
``adb reverse tcp:8090 tcp:8090``, open http://localhost:8090 in the Quest
Browser and choose ENTER VR or ENTER SEE-THROUGH (passthrough). ``localhost``
matters: WebXR needs a secure context. three.js is served from this package,
so the headset needs no internet.

Controls: grip moves an arm (release to clutch), trigger closes its gripper,
left X resets, left Y switches between the visual meshes and the collision shapes. With one arm the left grip
drags the scene; with two arms hold the left stick down to drag it.
"""
from __future__ import annotations

import json
import subprocess
import threading
import time
import uuid
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from ...types import DeviceState, hands_for

ROOT = Path(__file__).parent


def _dump(value) -> bytes:
    return json.dumps(value, separators=(",", ":")).encode()


class WebXRBridge:
    def __init__(self, port: int = 8090, host: str = "127.0.0.1", stale_after: float = 0.25, show: str = "visual"):
        self.show = "collision" if show == "collision" else "visual"  # the layer the headset draws first
        self.stale_after = float(stale_after)
        self.hands = ["right"]
        self._lock = threading.Lock()
        self._scene_id = uuid.uuid4().hex
        self._geometry = b"[]"
        self._state = b"{}"
        self._config = _dump(dict(hands=self.hands, layer=self.show))
        self._sequence = 0
        self._input: dict[str, dict] = {}
        self._received = 0.0
        self._reset = False
        self._server = ThreadingHTTPServer((host, int(port)), self._handler())
        self.port = self._server.server_address[1]
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        self.url = f"http://localhost:{self.port}"

    def open_on_headset(self) -> bool:
        """Forward the port to a USB-connected headset and open the page in the Quest Browser.

        Returns whether it worked. Entering VR or see-through still needs a button press on the
        page: browsers only start an immersive session from a user action.
        """
        manual = (f"[simteleop] Quest: run `adb reverse tcp:{self.port} tcp:{self.port}` and open {self.url} "
                  "in the Quest Browser.")

        def adb(*args):
            return subprocess.run(["adb", *args], capture_output=True, text=True, timeout=15)

        try:
            devices = [line.split()[0] for line in adb("devices").stdout.splitlines()[1:] if line.strip().endswith("device")]
            if not devices:
                print("[simteleop] Quest: no headset found by adb (cable, developer mode, USB debugging prompt).\n" + manual, flush=True)
                return False
            if adb("reverse", f"tcp:{self.port}", f"tcp:{self.port}").returncode != 0:
                print(manual, flush=True)
                return False
            # The documented way to open a URL in the Quest Browser; fall back to a plain view intent.
            opened = adb("shell", "am", "start", "-n", "com.oculus.vrshell/.MainActivity", "-d", "apk://com.oculus.browser",
                         "-e", "uri", self.url)
            if opened.returncode != 0 or "Error" in opened.stdout + opened.stderr:
                opened = adb("shell", "am", "start", "-a", "android.intent.action.VIEW", "-d", self.url)
            if opened.returncode != 0 or "Error" in opened.stdout + opened.stderr:
                print(f"[simteleop] Quest: port forwarded. Open {self.url} in the Quest Browser.", flush=True)
                return False
        except (OSError, subprocess.SubprocessError):
            print("[simteleop] Quest: adb is not available.\n" + manual, flush=True)
            return False
        print(f"[simteleop] Quest: opened {self.url} in the headset. Put it on and select ENTER VR or ENTER SEE-THROUGH.", flush=True)
        return True

    # ---------------------------------------------------------------- viewer
    def set_scene(self, geoms) -> None:
        geometry = [
            dict(name=geom.name, vertices=np.round(geom.vertices, 5).reshape(-1).tolist(),
                 faces=geom.faces.reshape(-1).tolist(), robot=bool(geom.is_robot), layer=geom.layer,
                 color=(geom.color[0] << 16) | (geom.color[1] << 8) | geom.color[2])
            for geom in geoms
        ]
        with self._lock:
            self._scene_id = uuid.uuid4().hex
            self._geometry = _dump(geometry)
            self._state = b"{}"

    def update(self, poses) -> None:
        self._sequence += 1
        state = _dump(dict(scene_id=self._scene_id, sequence=self._sequence, poses=np.round(poses, 6).tolist()))
        with self._lock:
            self._state = state

    # ---------------------------------------------------------------- device
    def start(self, arm_names, ee_poses) -> None:
        self.hands = hands_for(arm_names)
        with self._lock:
            self._config = _dump(dict(hands=self.hands, layer=self.show))

    def read(self) -> list[DeviceState]:
        with self._lock:
            data, received = dict(self._input), self._received
            reset, self._reset = self._reset, False
        fresh = time.monotonic() - received < self.stale_after
        states = []
        for hand in self.hands:
            packet = data.get(hand) if fresh else None
            if packet is None:
                states.append(DeviceState(connected=False, reset=reset))
            else:
                states.append(DeviceState(pose=packet["pose"], gripper=packet["trigger"], engaged=packet["grip"], reset=reset))
        return states

    def on_reset(self, ee_poses) -> None:
        with self._lock:
            self._input, self._received = {}, 0.0

    def consume_reset(self) -> bool:
        return False  # resets arrive through read()

    def close(self) -> None:
        self._server.shutdown()
        self._server.server_close()

    # ------------------------------------------------------------------ http
    @staticmethod
    def _parse_input(body: bytes) -> dict[str, dict]:
        hands = json.loads(body)["hands"]
        parsed = {}
        for hand in ("left", "right"):
            if hand not in hands:
                continue
            item = hands[hand]
            pose = np.asarray(item["pose"], dtype=float)
            trigger = float(item["trigger"])
            if pose.shape != (7,) or not np.isfinite(pose).all() or np.linalg.norm(pose[3:]) < 0.5 or not np.isfinite(trigger):
                raise ValueError("Invalid controller packet")
            parsed[hand] = dict(pose=pose, grip=bool(item["grip"]), trigger=float(np.clip(trigger, 0.0, 1.0)))
        return parsed

    def _handler(self):
        bridge = self

        class Handler(SimpleHTTPRequestHandler):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, directory=str(ROOT), **kwargs)

            def log_message(self, *args):
                pass

            def _reply(self, code, body=b"", scene_id=None):
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                if scene_id:
                    self.send_header("X-Scene-ID", scene_id)
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_GET(self):
                path = self.path.split("?", 1)[0]
                if path in ("/geometry", "/state", "/config"):
                    with bridge._lock:
                        body = {"/geometry": bridge._geometry, "/state": bridge._state, "/config": bridge._config}[path]
                        scene_id = bridge._scene_id
                    self._reply(200, body, scene_id)
                elif path in ("/", "/index.html"):
                    self.path = "/index.html"
                    super().do_GET()
                elif path.startswith("/vendor/") and ".." not in path and path.endswith(".js"):
                    super().do_GET()  # three.js, shipped with the package
                else:
                    self.send_error(404)

            def do_POST(self):
                try:
                    size = int(self.headers.get("Content-Length", 0))
                    if not 0 <= size < 4096:
                        raise ValueError("Request too large")
                    body = self.rfile.read(size)
                    if self.path == "/reset":
                        with bridge._lock:
                            bridge._reset = True
                    elif self.path == "/input":
                        parsed = bridge._parse_input(body)
                        with bridge._lock:
                            bridge._input, bridge._received = parsed, time.monotonic()
                    else:
                        self.send_error(404)
                        return
                    self._reply(204)
                except (ValueError, KeyError, TypeError):
                    self.send_error(400)

        return Handler

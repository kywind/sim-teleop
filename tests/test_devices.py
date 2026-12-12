import json
import urllib.error
import urllib.request

import numpy as np
import pytest

from simteleop import TeleopLoop
from simteleop.devices.webxr import WebXRBridge


def _get(port, path):
    with urllib.request.urlopen(f"http://127.0.0.1:{port}{path}", timeout=3) as response:
        return response.status, response.headers, response.read()


def _post(port, path, payload):
    request = urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=json.dumps(payload).encode(), method="POST")
    with urllib.request.urlopen(request, timeout=3) as response:
        return response.status


def test_webxr_bridge_protocol(fake_backend):
    backend = fake_backend(("left", "right"))
    bridge = WebXRBridge(port=0)
    try:
        loop = TeleopLoop(backend, bridge, [bridge], verbose=False)
        loop.start()
        start = backend.ee_poses()
        port = bridge.port
        page = _get(port, "/")[2]
        assert b"simteleop headset view" in page and b"immersive-ar" in page
        assert b"https://" not in page and b"cdn" not in page  # nothing is fetched from the internet
        status, headers, script = _get(port, "/vendor/three.module.js")
        assert status == 200 and "javascript" in headers["Content-Type"] and len(script) > 1_000_000
        assert b"createButton" in _get(port, "/vendor/addons/webxr/VRButton.js")[2]
        with pytest.raises(urllib.error.HTTPError):
            _get(port, "/__init__.py")  # only the page and its scripts are served
        assert json.loads(_get(port, "/config")[2]) == {"hands": ["left", "right"], "layer": "visual"}
        status, headers, body = _get(port, "/geometry")
        geometry = json.loads(body)
        assert len(geometry) == 2 and geometry[0]["faces"] == [0, 1, 2] and geometry[0]["color"] == (10 << 16) | (20 << 8) | 30
        state = json.loads(_get(port, "/state")[2])
        assert state["scene_id"] == headers["X-Scene-ID"] and len(state["poses"]) == 2

        hand = lambda x, grip: dict(pose=[x, 0, 0, 0, 0, 0, 1], grip=grip, trigger=1.0)
        loop.tick()  # nothing received: stale
        assert _post(port, "/input", dict(hands=dict(right=hand(0.0, False), left=hand(0.0, False)))) == 204
        loop.tick()
        _post(port, "/input", dict(hands=dict(right=hand(0.0, True), left=hand(0.0, False))))
        loop.tick()
        _post(port, "/input", dict(hands=dict(right=hand(0.2, True), left=hand(0.5, False))))
        loop.tick()
        np.testing.assert_allclose(backend.poses[1, :3], start[1, :3] + [0.2, 0, 0], atol=1e-9)
        np.testing.assert_allclose(backend.poses[0], start[0], atol=1e-9)
        assert backend.grippers.tolist() == [0.0, 1.0]

        with pytest.raises(urllib.error.HTTPError):
            _post(port, "/input", dict(hands=dict(right=dict(pose=[0] * 7, grip=True, trigger=0))))  # zero quaternion
        assert _post(port, "/reset", {}) == 204
        loop.tick()
        assert backend.resets == 2
    finally:
        bridge.close()

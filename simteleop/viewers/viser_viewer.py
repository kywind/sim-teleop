from __future__ import annotations

import numpy as np


class ViserViewer:
    """Show the scene in a browser with viser (http://localhost:<port>)."""

    def __init__(self, port: int = 8080, host: str = "0.0.0.0", server=None, title: str = "simteleop"):
        import viser

        self.server = server if server is not None else viser.ViserServer(host=host, port=port, verbose=False)
        self._owns_server = server is None
        self._handles = []
        self._last = None
        self._reset = False
        self._gui = [self.server.gui.add_markdown(f"**{title}**")]
        button = self.server.gui.add_button("Reset scene")
        button.on_click(lambda _event: setattr(self, "_reset", True))
        self._gui.append(button)
        self._status = self.server.gui.add_markdown("")
        self._gui.append(self._status)

        self._camera = ((1.9, -1.6, 1.9), (0.4, 0.0, 0.9))
        #: "visual" or "collision" to draw only that layer of a scene that carries both; "all" draws everything.
        self.show = "all"

        @self.server.on_client_connect
        def _camera(client):
            client.camera.position, client.camera.look_at = self._camera

        print(f"[simteleop] Viewer: http://localhost:{self.server.get_port()}", flush=True)

    @property
    def port(self) -> int:
        return self.server.get_port()

    def set_scene(self, geoms) -> None:
        with self.server.atomic():
            for handle in self._handles:
                handle.remove()
            self._handles = [
                self.server.scene.add_mesh_simple(
                    f"/scene/geom_{i}", vertices=geom.vertices, faces=geom.faces, color=geom.color,
                    flat_shading=False, side="double",
                    visible=self.show == "all" or geom.layer in ("both", self.show),
                )
                for i, geom in enumerate(geoms)
            ]
        self._last = None

    def update(self, poses: np.ndarray) -> None:
        poses = np.asarray(poses, dtype=float)
        if self._last is None or self._last.shape != poses.shape:
            changed = np.arange(len(poses))
        else:
            changed = np.flatnonzero(np.abs(poses - self._last).max(axis=1) > 1e-6)
        if len(changed):
            with self.server.atomic():
                for i in changed:
                    x, y, z, qx, qy, qz, qw = poses[i]
                    self._handles[i].position = (x, y, z)
                    self._handles[i].wxyz = (qw, qx, qy, qz)
        self._last = poses.copy()

    def set_camera(self, position, look_at) -> None:
        """Camera for browsers that connect from now on, and for those already connected."""
        self._camera = (tuple(float(v) for v in position), tuple(float(v) for v in look_at))
        for client in self.server.get_clients().values():
            client.camera.position, client.camera.look_at = self._camera

    def set_status(self, text: str) -> None:
        self._status.content = text

    def consume_reset(self) -> bool:
        requested, self._reset = self._reset, False
        return requested

    def close(self) -> None:
        for handle in [*self._handles, *self._gui]:
            handle.remove()
        self._handles, self._gui = [], []
        if self._owns_server:
            self.server.stop()

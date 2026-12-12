"""Command line entry point: ``python -m simteleop --sim mujoco --robot bimanual_yam --task peg --device quest``."""
from __future__ import annotations

import argparse

from . import scene as S
from . import tasks as T
from .loop import TeleopLoop

SIMS = ("mujoco", "newton")
DEVICES = ("gizmo", "quest")


def make_backend(args):
    # The headset switches between visual and collision shapes, so it gets both.
    show = "all" if args.device == "quest" else args.show
    if args.sim == "mujoco":
        if args.model:
            from .backends.mujoco_backend import ArmSpec, MujocoBackend

            if not args.ee:
                raise SystemExit("--model needs --ee (one site or body name per arm)")
            names = ("right",) if len(args.ee) == 1 else ("left", "right")
            if len(args.ee) > 2:
                raise SystemExit("At most two arms are supported")
            grippers = args.gripper_actuator or []
            arms = [
                ArmSpec(name=name, ee=ee, gripper_actuators=(grippers[i],) if i < len(grippers) else (),
                        gripper_open=args.gripper_open, gripper_closed=args.gripper_closed)
                for i, (name, ee) in enumerate(zip(names, args.ee))
            ]
            return MujocoBackend(args.model, arms, show=show)
        from .backends import mujoco_scenes

        return mujoco_scenes.make(args.robot, args.task, show=show)
    from .backends import newton_backend

    return newton_backend.make(args.robot, args.task, show=show)


def make_interface(args):
    """Return ``(device, viewers)`` for the chosen input path."""
    if args.device == "quest":
        from .devices.webxr import WebXRBridge

        bridge = WebXRBridge(port=args.xr_port, show=args.show)
        if args.no_open:
            print(f"[simteleop] Quest: run `adb reverse tcp:{bridge.port} tcp:{bridge.port}` and open {bridge.url} "
                  "in the Quest Browser.", flush=True)
        else:
            bridge.open_on_headset()
        viewers = [bridge]
        if args.monitor:
            from .viewers import ViserViewer

            monitor = ViserViewer(port=args.port)
            monitor.show = args.show
            viewers.append(monitor)
        return bridge, viewers
    from .devices.gizmo import GizmoDevice
    from .viewers import ViserViewer

    viewer = ViserViewer(port=args.port)
    return GizmoDevice(viewer), [viewer]


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(prog="simteleop", description="Teleoperate a simulated robot.")
    parser.add_argument("--sim", choices=SIMS, default="mujoco")
    parser.add_argument("--robot", choices=tuple(S.ROBOTS), default="franka_robotiq",
                        help="; ".join(f"{r.name}: {r.description}" for r in S.ROBOTS.values()))
    parser.add_argument("--task", choices=tuple(T.TASKS), default="cube",
                        help="; ".join(f"{t.name}: {t.goal}" for t in T.TASKS.values()))
    parser.add_argument("--scene", dest="robot", choices=tuple(S.ROBOTS), help=argparse.SUPPRESS)  # old name of --robot
    parser.add_argument("--device", choices=DEVICES, default="gizmo", type=lambda name: "quest" if name == "webxr" else name,
                        help="gizmo: drag targets in a browser tab. quest: Meta Quest controllers, with the scene inside "
                             "the headset (VR or see-through) through the Quest Browser.")
    parser.add_argument("--show", choices=("visual", "collision", "all"), default="visual",
                        help="Which shapes to display. 'collision' shows what the physics uses. With --device quest this is the first view, and left Y switches.")
    parser.add_argument("--port", type=int, default=8080, help="viser port")
    parser.add_argument("--xr-port", type=int, default=8090, help="port of the headset page")
    parser.add_argument("--no-open", action="store_true",
                        help="with --device quest, do not forward the port and open the page on the headset automatically")
    parser.add_argument("--monitor", action="store_true", help="with --device quest, also serve the browser view on --port")
    parser.add_argument("--scale", type=float, default=1.0, help="hand motion to robot motion ratio")
    parser.add_argument("--max-steps", type=int, default=None)
    custom = parser.add_argument_group("custom MuJoCo model (instead of --robot and --task)")
    custom.add_argument("--model", help="path to an MJCF file")
    custom.add_argument("--ee", action="append", help="end-effector site or body; repeat for a second arm (left first)")
    custom.add_argument("--gripper-actuator", action="append", help="gripper actuator; repeat per arm")
    custom.add_argument("--gripper-open", type=float, default=None, help="control value for open (default: top of range)")
    custom.add_argument("--gripper-closed", type=float, default=None, help="control value for closed (default: bottom of range)")
    args = parser.parse_args(argv)

    backend = make_backend(args)
    device, viewers = make_interface(args)
    if backend.task is not None:  # aim the browser view at the task
        x, y, z = backend.origin
        for viewer in viewers:
            aim = getattr(viewer, "set_camera", None)
            if aim is not None:
                aim((x + 0.75, y - 0.75, z + 0.6), (x, y, z + 0.08))
    loop = TeleopLoop(backend, device, viewers, scale=args.scale)
    try:
        loop.run(max_steps=args.max_steps)
    finally:
        device.close()
        for viewer in viewers:
            if viewer is not device:
                viewer.close()
        backend.close()


if __name__ == "__main__":
    main()

"""Backend interface: the agent talks to a robot only through this. SimBackend (default) wraps the pure-Python
simulator. The real NASA Astrobee ROS adapter is a stub in ros_adapter.py and is OFF by default."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable, Optional, Protocol

from .commands import Command
from .config import World
from .geometry import as_vec
from .simulator import SimRobot


@dataclass
class ExecResult:
    ok: bool
    message: str
    data: dict[str, Any] = field(default_factory=dict)


class RobotBackend(Protocol):
    name: str
    world: World

    def snapshot(self) -> dict[str, Any]: ...
    def execute(self, cmd: Command, on_tick: Optional[Callable[[float], None]] = None) -> ExecResult: ...
    def stop(self) -> ExecResult: ...  # must be safe to call from another thread while execute() runs


class SimBackend:
    name = "sim"

    def __init__(self, robot: Optional[SimRobot] = None) -> None:
        self.robot = robot or SimRobot()
        self.world = self.robot.world

    def snapshot(self) -> dict[str, Any]:
        return self.robot.snapshot()

    def stop(self) -> ExecResult:
        r = self.robot.stop()
        return ExecResult(r["ok"], r["message"])

    def execute(self, cmd: Command, on_tick: Optional[Callable[[float], None]] = None) -> ExecResult:
        r, a = self.robot, cmd.args
        if cmd.name == "stop":
            return self.stop()
        if cmd.name == "resume":
            res = r.resume()
        elif cmd.name == "status":
            return ExecResult(True, "status", {"state": r.snapshot()})
        elif cmd.name == "move_to":
            res = r.fly_path([as_vec(p) for p in a["path"]], float(a.get("speed", 0.2)), float(a.get("accel", 0.01)), on_tick)
        elif cmd.name == "rotate":
            res = r.rotate(float(a["yaw_delta_deg"]), float(a.get("rate_dps", 10.0)), on_tick)
        elif cmd.name == "dock":
            res = r.dock()
        elif cmd.name == "undock":
            res = r.undock()
        elif cmd.name == "perch":
            res = r.perch()
        elif cmd.name == "unperch":
            res = r.unperch()
        elif cmd.name == "deploy_arm":
            res = r.deploy_arm()
        elif cmd.name == "stow_arm":
            res = r.stow_arm()
        elif cmd.name == "take_photo":
            res = r.take_photo()
        elif cmd.name == "wait":
            res = r.wait(float(a["seconds"]))
        else:  # unreachable behind the allowlist; refuse anyway
            return ExecResult(False, f"backend has no command '{cmd.name}'")
        extra = {k: v for k, v in res.items() if k not in ("ok", "message")}
        return ExecResult(bool(res["ok"]), str(res["message"]), extra)

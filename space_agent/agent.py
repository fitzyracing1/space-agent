"""The agent: plain language in, safety-checked commands out, every call logged.

handle(text):  log the request -> parse into commands -> if there is a stop, ONLY the stop runs -> otherwise for each
command: add any prerequisite steps (undock / unperch / stow arm / fly to the approach point), plan a path, run the
SafetyChecker, run it on the backend, log the call. The first refusal or failure stops the rest of the request."""
from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Optional

from .backends import ExecResult, RobotBackend, SimBackend
from .calllog import CallLog, new_call_id
from .commands import ALLOWLIST, Command
from .config import Limits, World
from .geometry import add, as_vec, dist
from .parser import parse_request
from .planner import plan_path
from .safety import BADREQ, CONFLICT, SafetyChecker, Verdict

SERVICE = "astrobee-sim"


@dataclass
class CommandResult:
    command: Command
    outcome: str            # executed | rejected | failed | skipped | superseded
    message: str
    codes: list[str] = field(default_factory=list)
    data: dict[str, Any] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return self.outcome == "executed"


@dataclass
class Reply:
    text: str
    results: list[CommandResult]


class Agent:
    def __init__(self, backend: Optional[RobotBackend] = None, limits: Optional[Limits] = None,
                 calllog: Optional[CallLog] = None, agent_id: str = "space-agent") -> None:
        self.backend = backend or SimBackend()
        self.world: World = self.backend.world
        self.limits = limits or Limits()
        self.safety = SafetyChecker(self.world, self.limits)
        self.calllog = calllog
        self.agent_id = agent_id

    # ---- the one thing that may be called from another thread, at any time, without waiting for anything
    def emergency_stop(self, reason: str = "emergency_stop() called") -> CommandResult:
        res = self.backend.stop()
        cmd = Command("stop", {"reason": reason}, reason)
        self._log(cmd, "stop", 200, "executed", res.message, [], request_id=new_call_id())
        return CommandResult(cmd, "executed", res.message)

    # ---- plain language
    def handle(self, text: str) -> Reply:
        rid = new_call_id()
        self._log_request(text, rid)
        cmds = parse_request(self.world, text)
        if any(c.name == "stop" for c in cmds):
            results = [self._run_one(next(c for c in cmds if c.name == "stop"), rid)]
            for c in cmds:
                if c.name == "superseded":
                    results.append(self._skip(c, "superseded", "dropped because the request contained a stop", rid))
            return Reply(self._render(results), results)
        results: list[CommandResult] = []
        queue = deque(cmds)
        halted = ""
        while queue:
            cmd = queue.popleft()
            if halted:
                results.append(self._skip(cmd, "skipped", halted, rid))
                continue
            if not cmd.args.get("_expanded"):
                pre = self._prerequisites(cmd, self.backend.snapshot())
                if pre:
                    cmd.args["_expanded"] = True
                    for p in reversed(pre + [cmd]):
                        queue.appendleft(p)
                    continue
            res = self._run_one(cmd, rid)
            results.append(res)
            if res.outcome in ("rejected", "failed"):
                halted = f"an earlier step ({cmd.name}) did not run: {res.message}"
            elif self.backend.snapshot().get("estop") and cmd.name not in ("resume",):
                halted = "a stop arrived while this request was running"
        return Reply(self._render(results), results)

    # ---- structured entry point (also what tests and other programs use)
    def run_command(self, cmd: Command, request_id: Optional[str] = None) -> CommandResult:
        return self._run_one(cmd, request_id or new_call_id())

    # ---- internals
    def _prerequisites(self, cmd: Command, st: dict) -> list[Command]:
        """Steps a person would take for granted. Each one is still individually safety-checked and logged."""
        pre: list[Command] = []
        n = cmd.name
        if n in ("move_to", "rotate", "perch", "deploy_arm"):
            if st["docked"]:
                pre.append(Command("undock", {"_expanded": True}, "auto: undock first"))
        if n in ("move_to", "rotate"):
            if st["perched"]:
                pre.append(Command("unperch", {"_expanded": True}, "auto: release the handrail first"))
            if st["arm"] != "stowed":
                pre.append(Command("stow_arm", {"_expanded": True}, "auto: stow the arm first"))
        if n == "dock" and not st["docked"]:
            if st["perched"]:
                pre.append(Command("unperch", {"_expanded": True}, "auto: release the handrail first"))
            if st["arm"] != "stowed":
                pre.append(Command("stow_arm", {"_expanded": True}, "auto: stow the arm first"))
            if dist(as_vec(st["pos"]), self.world.dock_approach) > self.limits.dock_capture_radius:
                mv = {"target": list(self.world.dock_approach), "purpose": "dock_approach", "_expanded": True}
                for k in ("speed", "accel"):
                    if k in cmd.args:
                        mv[k] = cmd.args[k]
                pre.append(Command("move_to", mv, "auto: fly to the dock approach point"))
        if n == "perch" and not st["perched"]:
            h = self.world.nearest_handrail(as_vec(st["pos"]))
            if dist(h, as_vec(st["pos"])) > self.limits.perch_radius:
                pre.append(Command("move_to", {"target": list(h), "_expanded": True}, "auto: fly to the nearest handrail"))
        return pre

    def _prepare(self, cmd: Command, st: dict) -> None:
        if cmd.name == "move_to":
            here = as_vec(st["pos"])
            if "by" in cmd.args and "target" not in cmd.args:
                cmd.args["target"] = list(add(here, as_vec(cmd.args["by"])))
            if "target" in cmd.args and "path" not in cmd.args:
                cmd.args["path"] = [list(p) for p in plan_path(self.world, here, as_vec(cmd.args["target"]))]
        if cmd.name == "rotate" and "yaw_delta_deg" not in cmd.args:
            cmd.args["yaw_delta_deg"] = 0.0

    def _run_one(self, cmd: Command, rid: str) -> CommandResult:
        t0 = time.perf_counter()
        try:
            st = self.backend.snapshot()
            if cmd.name in ALLOWLIST:
                self._prepare(cmd, st)
            verdict: Verdict = self.safety.check(cmd, st)
            if not verdict.allowed:
                msg = "REFUSED: " + "; ".join(verdict.reasons)
                self._log(cmd, cmd.name if cmd.name in ALLOWLIST else "unknown", verdict.status, "rejected", msg,
                          verdict.codes, rid, ms=(time.perf_counter() - t0) * 1000, state=_brief_state(st))
                return CommandResult(cmd, "rejected", msg, verdict.codes)
            res: ExecResult = self.backend.execute(cmd)
            outcome = "executed" if res.ok else "failed"
            status = 200 if res.ok else (409 if res.data.get("halted") else 500)
            self._log(cmd, cmd.name, status, outcome, res.message, [], rid, ms=(time.perf_counter() - t0) * 1000,
                      state=_brief_state(self.backend.snapshot()))
            return CommandResult(cmd, outcome, res.message, [], res.data)
        except Exception as e:  # noqa: BLE001 - never crash the agent, never leak internals
            msg = f"internal error: {type(e).__name__}"
            self._log(cmd, cmd.name if cmd.name in ALLOWLIST else "unknown", 500, "failed", msg, ["internal_error"], rid)
            return CommandResult(cmd, "failed", msg, ["internal_error"])

    def _skip(self, cmd: Command, outcome: str, why: str, rid: str) -> CommandResult:
        self._log(cmd, cmd.name if cmd.name in ALLOWLIST else "unknown", 409, outcome, why, [], rid)
        return CommandResult(cmd, outcome, why)

    def _log_request(self, text: str, rid: str) -> None:
        if self.calllog:
            self.calllog.record(service=SERVICE, method="REQUEST", path="/request", status=200, kind="request",
                                outcome="received", agent_call_id=rid, text=(text or "")[:500], backend=self.backend.name)

    def _log(self, cmd: Command, route: str, status: int, outcome: str, message: str, codes: list[str],
             request_id: str, ms: float = 0.0, state: "dict | None" = None) -> None:
        if not self.calllog:
            return
        kind = "stop" if cmd.name == "stop" else ("status" if cmd.name == "status" else "command")
        extra: dict[str, Any] = {"command": cmd.name, "args": cmd.brief()["args"], "message": message[:300],
                                 "reason_codes": codes, "backend": self.backend.name, "request_id": request_id}
        if cmd.source:
            extra["source_text"] = cmd.source[:200]
        if state is not None:
            extra["state"] = state
        self.calllog.record(service=SERVICE, method="CMD", path=f"/astrobee/{route}", status=status, kind=kind,
                            outcome=outcome, agent_call_id=request_id, ms=ms, **extra)

    def _render(self, results: list[CommandResult]) -> str:
        lines = []
        for r in results:
            if r.command.name == "status" and r.ok:
                lines.append(format_status(r.data.get("state", {})))
            elif r.outcome == "superseded" and r.command.name == "superseded":
                lines.append(f"[superseded] '{r.command.args.get('text', '')}': {r.message}")
            else:
                lines.append(f"[{r.outcome}] {r.command.name}: {r.message}")
        return "\n".join(lines) or "Nothing to do."


def _brief_state(st: dict) -> dict:
    return {k: st[k] for k in ("pos", "battery_pct", "docked", "perched", "arm", "estop", "module") if k in st}


def format_status(st: dict) -> str:
    if not st:
        return "status unavailable"
    where = st.get("module") or "outside module bounds"
    flags = ("DOCKED" if st["docked"] else "free-flying") + (", PERCHED" if st["perched"] else "") + (", ESTOP LATCHED" if st["estop"] else "")
    return (f"position {st['pos']} m in {where}; yaw {st['rpy_deg'][2]} deg; battery {st['battery_pct']}%; {flags}; "
            f"arm {st['arm']}/{st['gripper']}; photos {st['photos']}; sim time {st['t']} s")

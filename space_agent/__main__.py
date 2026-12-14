"""Command-line tool:  python -m space_agent <ask|repl|status|limits|calls|verify|reset|demo>   (SIMULATION ONLY)"""
from __future__ import annotations

import argparse
import dataclasses
import json
import sys
from pathlib import Path

from . import __version__
from .agent import Agent, format_status
from .backends import SimBackend
from .calllog import CallLog
from .config import Limits
from .simulator import SimRobot

BANNER = "space-agent: SIMULATION ONLY. This never controls a real Astrobee. Real on-orbit control needs NASA approval (Astrobee Guest Science program)."


def build_agent(args: argparse.Namespace) -> "tuple[Agent, SimRobot | None]":
    home = Path(args.home)
    log = CallLog(home / "calls.jsonl")
    if args.backend == "ros":
        from .ros_adapter import BackendDisabled, RosAstrobeeBackend
        try:
            return Agent(RosAstrobeeBackend(enable=args.enable_ros), calllog=log), None
        except BackendDisabled as e:
            print("ROS backend unavailable: " + str(e), file=sys.stderr)
            raise SystemExit(2)
    robot = SimRobot()
    state = home / "state.json"
    if state.exists():
        robot.load(json.loads(state.read_text(encoding="utf-8")))
    return Agent(SimBackend(robot), calllog=log), robot


def save(args: argparse.Namespace, robot: "SimRobot | None") -> None:
    if robot is not None:
        p = Path(args.home) / "state.json"
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(robot.to_dict()), encoding="utf-8")


def cli(argv: "list[str] | None" = None) -> int:
    ap = argparse.ArgumentParser(prog="space-agent", description=BANNER)
    ap.add_argument("--home", default=".space-agent", help="folder for state.json and calls.jsonl (default: ./.space-agent)")
    ap.add_argument("--backend", choices=["sim", "ros"], default="sim")
    ap.add_argument("--enable-ros", action="store_true", help="required for --backend ros (needs ROS + nasa/astrobee)")
    ap.add_argument("--version", action="version", version=__version__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("ask", help='run one request, e.g. ask "move to the airlock"')
    a.add_argument("text", nargs="+")
    a.add_argument("--json", action="store_true")
    sub.add_parser("repl", help="interactive prompt")
    sub.add_parser("status")
    sub.add_parser("limits", help="print the safety limits and the station model")
    c = sub.add_parser("calls", help="show the last calls from the log")
    c.add_argument("-n", type=int, default=10)
    v = sub.add_parser("verify", help="check the call log's hash chain")
    v.add_argument("--anchor", help="'<count>:<head hash>' saved earlier; also catches a truncated tail")
    sub.add_parser("reset", help="put the simulated robot back on its dock (the call log is kept)")
    sub.add_parser("demo", help="run a short scripted demo in a throwaway simulation (touches no files)")
    args = ap.parse_args(argv)

    if args.cmd == "demo":
        agent = Agent(SimBackend(SimRobot()))
        print(BANNER)
        for line in ["status", "move to the airlock", "take a photo", "move to rack a", "move to the lab at 2 m/s",
                     "fly to the kibo and stop", "resume", "dock", "status"]:
            print("\n> " + line)
            print(agent.handle(line).text)
        return 0
    if args.cmd == "limits":
        agent = Agent()
        print(BANNER)
        print(json.dumps(dataclasses.asdict(agent.limits), indent=2))
        for m in agent.world.modules:
            print(f"module {m.name}: {m.lo} .. {m.hi}")
        for k in agent.world.keepouts:
            print(f"KEEP-OUT {k.name}: {k.lo} .. {k.hi}")
        print("(illustrative layout, not real ISS coordinates)")
        return 0
    agent, robot = build_agent(args)
    if args.cmd == "ask":
        reply = agent.handle(" ".join(args.text))
        if args.json:
            print(json.dumps([{"command": r.command.name, "outcome": r.outcome, "message": r.message, "codes": r.codes}
                              for r in reply.results], indent=2))
        else:
            print(reply.text)
        save(args, robot)
        return 0 if all(r.outcome in ("executed", "superseded") for r in reply.results) else 1
    if args.cmd == "repl":
        print(BANNER + "\nType a request, or 'quit'.")
        while True:
            try:
                line = input("space> ").strip()
            except EOFError:
                break
            if line in ("quit", "exit"):
                break
            if line:
                print(agent.handle(line).text)
                save(args, robot)
        return 0
    if args.cmd == "status":
        print(format_status(agent.backend.snapshot()))
        return 0
    if args.cmd == "reset":
        p = Path(args.home) / "state.json"
        if p.exists():
            p.write_text(json.dumps(SimRobot().to_dict()), encoding="utf-8")  # overwrite state; nothing is deleted
        print("simulated robot reset to the dock")
        return 0
    if args.cmd == "calls":
        for e in agent.calllog.events(args.n):
            print(f"#{e['seq']} {e['ts']} {e['kind']:<8} {e.get('command', e['path']):<12} {e['status']} {e.get('outcome')}  {e.get('message', e.get('text', ''))}")
        return 0
    if args.cmd == "verify":
        ok, msg = agent.calllog.verify(args.anchor)
        print(("call log verified: " if ok else "CALL LOG FAILED VERIFICATION: ") + msg)
        return 0 if ok else 1
    return 0


if __name__ == "__main__":
    raise SystemExit(cli())

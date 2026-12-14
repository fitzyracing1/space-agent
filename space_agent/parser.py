"""Plain language -> structured commands. Rule-based on purpose (no network, no model): it can only ever produce
Command objects, and the safety layer still checks every one. Unknown text becomes an "unknown" command that is refused."""
from __future__ import annotations

import re

from .commands import Command
from .config import World

NUM = r"-?\d+(?:\.\d+)?"
VERBS = r"(?:move|go|fly|dock|undock|take|stop|status|perch|unperch|rotate|turn|wait|deploy|stow|resume|photograph|snap|return|navigate|head|float)"
SPLIT = re.compile(r"\s*(?:;|\bthen\b|\bafter that\b|,\s*(?=[a-z])|\band\s+(?=" + VERBS + r"\b))\s*")

STOP_RE = re.compile(r"\b(stop|halt|freeze|abort|e-?stop|emergency|stand still|hold still)\b")
RESUME_RE = re.compile(r"\b(resume|re-?enable|clear (the )?stop|carry on)\b")
STATUS_RE = re.compile(r"\b(status|battery|where are you|health|report|how are you)\b")
UNDOCK_RE = re.compile(r"\b(undock|leave the dock|depart the dock)\b")
DOCK_RE = re.compile(r"\b(dock|return to (the )?(dock|charger|berth)|go home|go charge|charge up|recharge)\b")
UNPERCH_RE = re.compile(r"\b(unperch|let go|release (the )?handrail)\b")
PERCH_RE = re.compile(r"\b(perch|grab (a |the )?handrail|grip (a |the )?handrail)\b")
DEPLOY_RE = re.compile(r"\bdeploy (the )?arm\b")
STOW_RE = re.compile(r"\b(stow|retract) (the )?arm\b")
PHOTO_RE = re.compile(r"\b(photo|picture|photograph|snapshot|snap|image)\b")
WAIT_RE = re.compile(r"\bwait(?: for)?\s+(" + NUM + r")\s*(s|sec|secs|seconds?|m|min|mins|minutes?)\b")
ROTATE_RE = re.compile(r"\b(rotate|turn|spin|yaw|pivot)\b")
MOVE_RE = re.compile(r"\b(move|go|fly|navigate|head|float|travel|proceed|take me)\b")
SPEED_RE = re.compile(r"\b(?:at|with)?\s*(?:a )?(?:speed(?: of)?\s*)?(" + NUM + r")\s*(?:m/s|mps|meters? per second|metres? per second)\b")
ACCEL_RE = re.compile(r"\b(?:accel(?:eration)?(?: of)?|accelerating at)\s*(" + NUM + r")\s*(?:m/s\^?2|m/s²)")
COORD_RE = re.compile(r"(" + NUM + r")\s*(?:,|\s)\s*(" + NUM + r")\s*(?:,|\s)\s*(" + NUM + r")")
REL_RE = re.compile(r"(" + NUM + r")\s*(?:m|meters?|metres?)?\s*(forward|forwards|back|backward|backwards|left|right|up|down)\b")
REL_AXIS = {"forward": (1, 0, 0), "forwards": (1, 0, 0), "back": (-1, 0, 0), "backward": (-1, 0, 0), "backwards": (-1, 0, 0),
            "left": (0, 1, 0), "right": (0, -1, 0), "up": (0, 0, 1), "down": (0, 0, -1)}
ANGLE_RE = re.compile(r"(" + NUM + r")\s*(?:deg|degrees?|°)?")


def split_clauses(text: str) -> list[str]:
    return [c.strip() for c in SPLIT.split(text.lower().strip().rstrip(".!")) if c and c.strip()]


def _place(world: World, clause: str) -> "str | None":
    # longest alias first so "node 2" wins over "lab"
    for alias in sorted(world.aliases, key=len, reverse=True):
        if re.search(r"(?<![a-z0-9])" + re.escape(alias) + r"(?![a-z0-9])", clause):
            return world.aliases[alias]
    return None


def parse_clause(world: World, clause: str) -> Command:
    c = clause
    extra: dict = {}
    sp = SPEED_RE.search(c)
    if sp:
        extra["speed"] = float(sp.group(1))
    ac = ACCEL_RE.search(c)
    if ac:
        extra["accel"] = float(ac.group(1))

    if STOP_RE.search(c):
        return Command("stop", {}, clause)
    if RESUME_RE.search(c):
        return Command("resume", {}, clause)
    m = WAIT_RE.search(c)
    if m:
        secs = float(m.group(1)) * (60.0 if m.group(2).startswith("m") else 1.0)
        return Command("wait", {"seconds": secs}, clause)
    if UNDOCK_RE.search(c):
        return Command("undock", {}, clause)
    if DOCK_RE.search(c):
        return Command("dock", dict(extra), clause)
    if UNPERCH_RE.search(c):
        return Command("unperch", {}, clause)
    if PERCH_RE.search(c):
        return Command("perch", dict(extra), clause)
    if DEPLOY_RE.search(c):
        return Command("deploy_arm", {}, clause)
    if STOW_RE.search(c):
        return Command("stow_arm", {}, clause)
    if PHOTO_RE.search(c):
        return Command("take_photo", {}, clause)
    if ROTATE_RE.search(c):
        a = ANGLE_RE.search(c)
        if a:
            ang = float(a.group(1))
            if re.search(r"\b(right|clockwise)\b", c) and "counter" not in c:
                ang = -ang
            return Command("rotate", {"yaw_delta_deg": ang, **{k: v for k, v in extra.items() if k == "speed"}}, clause)
        return Command("unknown", {"text": clause, "why": "rotate needs an angle"}, clause)
    if MOVE_RE.search(c):
        cm = COORD_RE.search(c)
        if cm:
            return Command("move_to", {"target": [float(cm.group(i)) for i in (1, 2, 3)], **extra}, clause)
        place = _place(world, c)
        if place:
            return Command("move_to", {"target": list(world.places[place]), "place": place, **extra}, clause)
        rels = REL_RE.findall(c)
        if rels:
            d = [0.0, 0.0, 0.0]
            for amount, word in rels:
                ax = REL_AXIS[word]
                for i in range(3):
                    d[i] += float(amount) * ax[i]
            return Command("move_to", {"by": d, **extra}, clause)
        return Command("unknown", {"text": clause, "why": "no destination found"}, clause)
    if STATUS_RE.search(c):
        return Command("status", {}, clause)
    return Command("unknown", {"text": clause}, clause)


def parse_request(world: World, text: str) -> list[Command]:
    text = (text or "")[:2000]
    # a stop anywhere in the request wins over everything else in it
    if STOP_RE.search(text.lower()):
        return [Command("stop", {}, text.strip())] + [
            Command("superseded", {"text": c}, c) for c in split_clauses(text) if not STOP_RE.search(c)]
    return [parse_clause(world, c) for c in split_clauses(text)] or [Command("unknown", {"text": text}, text)]

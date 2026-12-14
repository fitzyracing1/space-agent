"""The agent's command vocabulary. ALLOWLIST is the only set of command names that can ever run."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

# Every command the agent may execute. Anything else is refused by the safety layer ("not_allowlisted").
ALLOWLIST = frozenset({
    "stop", "resume", "status",
    "move_to", "rotate", "dock", "undock", "perch", "unperch",
    "deploy_arm", "stow_arm", "take_photo", "wait",
})
READ_ONLY = frozenset({"status"})
MOTION = frozenset({"move_to", "rotate", "dock", "undock", "perch", "unperch", "deploy_arm", "stow_arm"})


@dataclass
class Command:
    name: str
    args: dict[str, Any] = field(default_factory=dict)
    source: str = ""  # the clause of the request this came from (for the log)

    def brief(self) -> dict:
        return {"name": self.name, "args": {k: v for k, v in self.args.items() if not k.startswith("_")}}

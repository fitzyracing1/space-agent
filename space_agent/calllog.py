"""Append-only JSONL call log, in the same style as telegram-agent / agent-call-system / quno-calls:
the same event fields (ts, method, path, route, service, callee, status, ok, kind, outcome, caller, caller_source,
agent_id, agent_call_id, ms) plus a sha256 hash chain (prev_hash, hash) so edits, deletions and reordering are
detectable. Only public facts are logged: request text, command names and arguments, verdicts. No secrets exist here."""
from __future__ import annotations

import hashlib
import json
import re
import threading
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

GENESIS = "0" * 64


def clean_agent_id(raw: str) -> str:
    return re.sub(r"[^A-Za-z0-9._:@/+-]", "-", (raw or "").strip())[:128] or "space-agent"


def now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def new_call_id() -> str:
    return "sp-" + uuid.uuid4().hex[:16]


def canonical(obj: Any) -> str:
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), ensure_ascii=False)


def entry_hash(event: dict) -> str:
    return hashlib.sha256(canonical({k: v for k, v in event.items() if k != "hash"}).encode("utf-8")).hexdigest()


def verify_chain(path: "str | Path", anchor: "str | None" = None) -> tuple[bool, str]:
    """Check the hash chain. anchor is '<count>:<head hash>' kept OUTSIDE the file; it is what catches tail truncation."""
    p = Path(path)
    if not p.exists():
        return (anchor is None, "no call log yet" if anchor is None else "call log is MISSING but an anchor says it had entries")
    prev, n = GENESIS, 0
    for lineno, line in enumerate(p.read_text(encoding="utf-8").splitlines(), 1):
        try:
            ev = json.loads(line)
        except ValueError:
            return False, f"line {lineno}: not valid JSON (log was edited or corrupted)"
        if not isinstance(ev, dict) or ev.get("prev_hash") != prev:
            return False, f"line {lineno}: chain broken (an entry was removed, reordered or inserted before it)"
        if ev.get("hash") != entry_hash(ev):
            return False, f"line {lineno}: entry hash mismatch (entry was edited)"
        if ev.get("seq") != n + 1:
            return False, f"line {lineno}: sequence number out of order"
        prev, n = ev["hash"], n + 1
    if anchor:
        try:
            a_n, a_head = anchor.split(":", 1)
            if int(a_n) != n or a_head != prev:
                return False, f"head is {n}:{prev[:12]}... but the anchor says {a_n}:{a_head[:12]}... (log was truncated or replaced)"
        except ValueError:
            return False, "anchor is unreadable"
    return True, f"ok: {n} entries, head {prev[:16]}, anchor {n}:{prev}"


class CallLog:
    def __init__(self, path: "str | Path", agent_id: str = "space-agent") -> None:
        self.path = Path(path)
        self.agent_id = clean_agent_id(agent_id)
        self._lock = threading.Lock()
        self._seq, self._prev = 0, GENESIS
        if self.path.exists():
            last = None
            with self.path.open(encoding="utf-8") as f:
                for line in f:
                    if line.strip():
                        self._seq += 1
                        last = line
            try:
                if last:
                    self._prev = json.loads(last).get("hash") or GENESIS
            except ValueError:
                self._prev = GENESIS

    def verify(self, anchor: "str | None" = None) -> tuple[bool, str]:
        return verify_chain(self.path, anchor)

    def anchor(self) -> str:
        return f"{self._seq}:{self._prev}"

    def record(self, *, service: str, method: str, path: str, status: int, kind: str, outcome: "str | None" = None,
               agent_call_id: "str | None" = None, ms: float = 0.0, **extra: Any) -> dict:
        route = path.split("?", 1)[0].rstrip("/") or "/"
        with self._lock:
            self._seq += 1
            ev = {"seq": self._seq, "ts": now_iso(), "method": method, "path": path, "route": route, "service": service,
                  "callee": f"{service}:{route}", "status": status, "ok": status < 400, "kind": kind, "outcome": outcome,
                  "caller": f"agent:{self.agent_id}", "caller_source": "x-agent-id", "agent_id": self.agent_id,
                  "agent_call_id": agent_call_id or new_call_id(), "ms": round(ms, 1), **extra, "prev_hash": self._prev}
            ev["hash"] = entry_hash(ev)
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open("a", encoding="utf-8") as f:
                f.write(json.dumps(ev, separators=(",", ":"), ensure_ascii=False) + "\n")
            self._prev = ev["hash"]
        return ev

    def events(self, limit: "int | None" = None) -> list[dict]:
        if not self.path.exists():
            return []
        out = []
        for line in self.path.read_text(encoding="utf-8").splitlines():
            try:
                out.append(json.loads(line))
            except ValueError:
                continue
        return out[-limit:] if limit else out

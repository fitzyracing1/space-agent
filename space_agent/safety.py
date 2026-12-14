"""The safety layer. Every command passes check() immediately before it runs. It never executes anything and never
changes state; it only says allowed/refused with machine-readable codes. Limits are REJECTED, never silently clamped.

Order: allowlist -> stop (always allowed, skips everything below) -> resume/status (always allowed) -> estop latch ->
command-specific checks (bounds, keep-out, speed, acceleration, battery, preconditions)."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

from .commands import ALLOWLIST, Command
from .config import EnergyModel, Limits, World
from .geometry import as_vec, dist, sample_segment
from .simulator import estimate_move_cost

# http-ish status codes used in the call log
LIMIT, CONFLICT, BADREQ = 403, 409, 400


@dataclass
class Verdict:
    allowed: bool
    codes: list[str] = field(default_factory=list)
    reasons: list[str] = field(default_factory=list)
    status: int = 200

    def refuse(self, code: str, reason: str, status: int = LIMIT) -> "Verdict":
        self.allowed = False
        if self.status == 200:
            self.status = status  # the first refusal sets the status
        self.codes.append(code)
        self.reasons.append(reason)
        return self


class SafetyChecker:
    def __init__(self, world: World, limits: "Limits | None" = None, energy: "EnergyModel | None" = None) -> None:
        self.world, self.limits, self.energy = world, limits or Limits(), energy or EnergyModel()

    def check(self, cmd: Command, st: dict[str, Any]) -> Verdict:
        v = Verdict(True)
        if cmd.name not in ALLOWLIST:
            return v.refuse("not_allowlisted", f"'{cmd.name}' is not an allowed command", BADREQ)
        if cmd.name == "stop":
            return v  # STOP ALWAYS WINS: no estop latch, battery, bounds or precondition can block it
        if cmd.name in ("resume", "status"):
            return v
        if st.get("estop"):
            return v.refuse("stopped_latched", "estop is latched by an earlier stop; say 'resume' to clear it", CONFLICT)
        handler = getattr(self, "_check_" + cmd.name)
        handler(cmd, st, v)
        return v

    # ---- helpers
    def _battery_ok(self, st: dict, cost_pct: float, v: Verdict, floor: "float | None" = None, what: str = "this") -> None:
        floor = self.limits.min_battery_pct if floor is None else floor
        have = float(st["battery_pct"])
        if have < floor:
            v.refuse("battery_low", f"battery {have:.1f}% is below the {floor:.0f}% minimum for {what}")
        elif have - cost_pct * self.limits.energy_margin < floor:
            v.refuse("battery_low", f"{what} needs about {cost_pct * self.limits.energy_margin:.1f}% and would leave the "
                                    f"battery under {floor:.0f}% (now {have:.1f}%)")

    # ---- per command
    def _check_move_to(self, cmd: Command, st: dict, v: Verdict) -> None:
        L, W = self.limits, self.world
        path = [as_vec(p) for p in cmd.args.get("path") or []]
        if len(path) < 2:
            v.refuse("bad_args", "move_to needs a planned path", BADREQ)
            return
        target = path[-1]
        here = as_vec(st["pos"])
        if dist(path[0], here) > 0.05:
            v.refuse("stale_path", "the path does not start where the robot is", CONFLICT)
        speed = float(cmd.args.get("speed", L.default_speed))
        accel = float(cmd.args.get("accel", L.default_accel))
        if not (speed > 0):
            v.refuse("bad_args", "speed must be positive", BADREQ)
        elif speed > L.max_speed:
            v.refuse("speed_limit", f"speed {speed:g} m/s is over the {L.max_speed:g} m/s limit")
        if not (accel > 0):
            v.refuse("bad_args", "acceleration must be positive", BADREQ)
        elif accel > L.max_accel:
            v.refuse("accel_limit", f"acceleration {accel:g} m/s^2 is over the {L.max_accel:g} m/s^2 limit")
        for p in path[1:]:
            ko = W.keepout_at(p)
            if ko:
                v.refuse("keep_out", f"waypoint {tuple(round(x, 2) for x in p)} is inside keep-out zone '{ko}'")
            elif W.module_at(p) is None:
                v.refuse("out_of_bounds", f"waypoint {tuple(round(x, 2) for x in p)} is outside every ISS module")
        if v.allowed:
            for a, b in zip(path, path[1:]):
                ko = W.keepout_on_segment(a, b)
                if ko:
                    v.refuse("path_keep_out", f"the route crosses keep-out zone '{ko}'")
                    break
                if any(W.module_at(p) is None for p in sample_segment(a, b)):
                    v.refuse("path_out_of_bounds", "the route leaves the module bounds")
                    break
        if v.allowed and speed > 0 and accel > 0:
            _, pct = estimate_move_cost(self.energy, path, min(speed, L.max_speed), min(accel, L.max_accel))
            if cmd.args.get("purpose") == "dock_approach":
                self._battery_ok(st, pct, v, floor=L.critical_battery_pct, what="the trip back to the dock")
            else:
                self._battery_ok(st, pct, v, what="this move")
        self._needs_free_flight(st, v, "move")

    def _needs_free_flight(self, st: dict, v: Verdict, what: str) -> None:
        if st["docked"]:
            v.refuse("precondition", f"cannot {what} while docked; undock first", CONFLICT)
        if st["perched"]:
            v.refuse("precondition", f"cannot {what} while perched; unperch first", CONFLICT)
        if st["arm"] != "stowed" and not st["perched"]:
            v.refuse("precondition", f"stow the arm before you {what}", CONFLICT)

    def _check_rotate(self, cmd: Command, st: dict, v: Verdict) -> None:
        L = self.limits
        delta = float(cmd.args.get("yaw_delta_deg", 0.0))
        rate = float(cmd.args.get("rate_dps", 10.0))
        if abs(delta) > 360.0:
            v.refuse("bad_args", "rotation is limited to 360 degrees per command", BADREQ)
        if not (0 < rate <= L.max_angular_speed_dps):
            v.refuse("angular_limit", f"rotation rate {rate:g} deg/s is outside 0..{L.max_angular_speed_dps:g} deg/s")
        self._needs_free_flight(st, v, "rotate")
        if v.allowed:
            self._battery_ok(st, abs(delta) * self.energy.rotate_pct_per_deg + 0.1, v, what="this rotation")

    def _check_dock(self, cmd: Command, st: dict, v: Verdict) -> None:
        if st["docked"]:
            return  # already docked: a harmless no-op, like the real action's ALREADY_DOCKED result
        if st["perched"]:
            v.refuse("precondition", "unperch before docking", CONFLICT)
        if st["arm"] != "stowed":
            v.refuse("precondition", "stow the arm before docking", CONFLICT)
        if dist(as_vec(st["pos"]), self.world.dock_approach) > self.limits.dock_capture_radius:
            v.refuse("precondition", "not at the dock approach point; fly there first", CONFLICT)
        if v.allowed:
            self._battery_ok(st, self.energy.dock_pct, v, floor=self.limits.critical_battery_pct, what="docking")

    def _check_undock(self, cmd: Command, st: dict, v: Verdict) -> None:
        if not st["docked"]:
            return
        self._battery_ok(st, self.energy.dock_pct, v, what="undocking (charge first)")

    def _check_perch(self, cmd: Command, st: dict, v: Verdict) -> None:
        if st["perched"]:
            return
        if st["docked"]:
            v.refuse("precondition", "cannot perch while docked; undock first", CONFLICT)
        near = self.world.nearest_handrail(as_vec(st["pos"]))
        if dist(near, as_vec(st["pos"])) > self.limits.perch_radius:
            v.refuse("precondition", f"no handrail within {self.limits.perch_radius:g} m", CONFLICT)
        if v.allowed:
            self._battery_ok(st, self.energy.perch_pct, v, what="perching")

    def _check_unperch(self, cmd: Command, st: dict, v: Verdict) -> None:
        return None

    def _check_deploy_arm(self, cmd: Command, st: dict, v: Verdict) -> None:
        if st["docked"]:
            v.refuse("precondition", "cannot deploy the arm while docked; undock first", CONFLICT)
        if v.allowed:
            self._battery_ok(st, self.energy.arm_pct, v, what="deploying the arm")

    def _check_stow_arm(self, cmd: Command, st: dict, v: Verdict) -> None:
        if st["perched"]:
            v.refuse("precondition", "cannot stow the arm while perched; unperch first", CONFLICT)

    def _check_take_photo(self, cmd: Command, st: dict, v: Verdict) -> None:
        self._battery_ok(st, self.energy.photo_pct, v, what="a photo")

    def _check_wait(self, cmd: Command, st: dict, v: Verdict) -> None:
        secs = float(cmd.args.get("seconds", 0))
        if not (0 < secs <= self.limits.max_wait_s):
            v.refuse("bad_args", f"wait must be 1..{self.limits.max_wait_s:g} seconds", BADREQ)

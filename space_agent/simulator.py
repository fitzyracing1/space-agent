"""A lightweight, dependency-free kinematic simulator of a free-flying robot: position, velocity, attitude,
battery, dock state and a perching arm. No physics engine: motion follows a trapezoidal speed profile along straight
segments, sampled at a fixed tick, and the battery drains from a simple energy model. Time is simulated (no sleeping)."""
from __future__ import annotations

import math
import threading
from typing import Any, Callable, Optional

from .config import EnergyModel, World, default_world
from .geometry import Vec, add, as_vec, dist, scale, sub

TICK = 0.1  # seconds of sim time per step


def wrap_deg(a: float) -> float:
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


def trapezoid(d: float, v: float, a: float) -> tuple[float, float, float, float]:
    """(t_accel, t_cruise, peak_speed, total_time) for covering d metres with speed cap v and accel cap a."""
    if d <= 0:
        return 0.0, 0.0, 0.0, 0.0
    if d >= v * v / a:
        ta = v / a
        tc = (d - v * v / a) / v
        return ta, tc, v, 2 * ta + tc
    vp = math.sqrt(d * a)
    ta = vp / a
    return ta, 0.0, vp, 2 * ta


def profile_at(d: float, ta: float, tc: float, vp: float, a: float, t: float) -> tuple[float, float, float]:
    """(distance, speed, signed accel) at time t."""
    if t <= ta:
        return 0.5 * a * t * t, a * t, a
    if t <= ta + tc:
        return 0.5 * a * ta * ta + vp * (t - ta), vp, 0.0
    td = min(t - ta - tc, ta)
    s = 0.5 * a * ta * ta + vp * tc + vp * td - 0.5 * a * td * td
    return min(s, d), max(vp - a * td, 0.0), -a


def estimate_move_cost(energy: EnergyModel, path: list[Vec], speed: float, accel: float) -> tuple[float, float]:
    """(seconds, battery %) for flying a polyline; used by the safety layer BEFORE anything moves."""
    secs = pct = 0.0
    for a, b in zip(path, path[1:]):
        d = dist(a, b)
        t = trapezoid(d, speed, accel)[3]
        secs += t
        pct += energy.hover_pct_per_s * t + energy.move_pct_per_m * d
    return secs, pct


class SimRobot:
    def __init__(self, world: Optional[World] = None, energy: Optional[EnergyModel] = None) -> None:
        self.world = world or default_world()
        self.energy = energy or EnergyModel()
        self.pos: list[float] = list(self.world.dock_pose)
        self.vel: list[float] = [0.0, 0.0, 0.0]
        self.rpy: list[float] = [0.0, 0.0, 0.0]  # roll, pitch, yaw in degrees
        self.battery = float(self.world.start_battery)
        self.docked = True
        self.perched = False
        self.arm = "stowed"       # stowed | deployed
        self.gripper = "open"     # open | closed
        self.estop = False        # latched by stop, cleared only by resume
        self.t = 0.0              # sim seconds
        self.photos = 0
        self.odometer = 0.0
        self.last_motion: dict[str, float] = {"max_speed": 0.0, "max_accel": 0.0, "seconds": 0.0, "meters": 0.0}
        self._abort = threading.Event()

    # ---- state
    def snapshot(self) -> dict[str, Any]:
        p = as_vec(self.pos)
        return {
            "pos": [round(x, 3) for x in self.pos], "vel": [round(x, 3) for x in self.vel],
            "rpy_deg": [round(x, 2) for x in self.rpy], "battery_pct": round(self.battery, 2),
            "docked": self.docked, "perched": self.perched, "arm": self.arm, "gripper": self.gripper,
            "estop": self.estop, "t": round(self.t, 2), "photos": self.photos, "odometer_m": round(self.odometer, 3),
            "module": self.world.module_at(p), "last_motion": dict(self.last_motion),
        }

    def to_dict(self) -> dict[str, Any]:
        return {"pos": self.pos, "vel": self.vel, "rpy": self.rpy, "battery": self.battery, "docked": self.docked,
                "perched": self.perched, "arm": self.arm, "gripper": self.gripper, "estop": self.estop, "t": self.t,
                "photos": self.photos, "odometer": self.odometer, "last_motion": self.last_motion}

    def load(self, d: dict[str, Any]) -> None:
        self.pos, self.vel, self.rpy = list(map(float, d["pos"])), list(map(float, d["vel"])), list(map(float, d["rpy"]))
        self.battery, self.docked, self.perched = float(d["battery"]), bool(d["docked"]), bool(d["perched"])
        self.arm, self.gripper, self.estop = str(d["arm"]), str(d["gripper"]), bool(d["estop"])
        self.t, self.photos, self.odometer = float(d["t"]), int(d["photos"]), float(d["odometer"])
        self.last_motion = {k: float(v) for k, v in d.get("last_motion", self.last_motion).items()}

    # ---- helpers
    def _drain(self, pct: float) -> None:
        self.battery = max(0.0, self.battery - pct)

    def _tick_idle(self, dt: float) -> None:
        self.t += dt
        if self.docked:
            self.battery = min(100.0, self.battery + self.energy.charge_pct_per_s * dt)
        else:
            self._drain(self.energy.hover_pct_per_s * dt)

    # ---- stop (thread-safe: touches only an Event and plain fields)
    def stop(self) -> dict[str, Any]:
        self._abort.set()
        self.vel = [0.0, 0.0, 0.0]
        self.estop = True
        return {"ok": True, "message": "stopped: all motion halted, estop latched until resume"}

    def resume(self) -> dict[str, Any]:
        self.estop = False
        self._abort.clear()
        return {"ok": True, "message": "estop cleared"}

    # ---- motion
    def fly_path(self, path: list[Vec], speed: float, accel: float,
                 on_tick: Optional[Callable[[float], None]] = None) -> dict[str, Any]:
        if self.estop:
            return {"ok": False, "message": "estop is latched; send resume first"}
        if self.docked or self.perched:
            return {"ok": False, "message": "cannot fly while docked or perched"}
        self._abort.clear()
        max_v = max_a = 0.0
        t0, odo0 = self.t, self.odometer
        for a, b in zip(path, path[1:]):
            d = dist(a, b)
            if d < 1e-9:
                continue
            u = scale(sub(b, a), 1.0 / d)
            ta, tc, vp, total = trapezoid(d, speed, accel)
            el, last_s = 0.0, 0.0
            while el < total - 1e-12:
                if self._abort.is_set():
                    self.vel = [0.0, 0.0, 0.0]
                    self._finish(t0, odo0, max_v, max_a)
                    return {"ok": False, "message": "motion HALTED by stop", "halted": True}
                el = min(el + TICK, total)
                s, v, acc = profile_at(d, ta, tc, vp, accel, el)
                self.pos = list(add(a, scale(u, s)))
                self.vel = list(scale(u, v))
                self.odometer += s - last_s
                self._drain(self.energy.move_pct_per_m * (s - last_s))
                last_s = s
                self._tick_idle(TICK)
                max_v, max_a = max(max_v, v), max(max_a, abs(acc))
                if on_tick:
                    on_tick(self.t)
                if self.battery <= 0.0:
                    break
            self.pos = list(b)
            self.vel = [0.0, 0.0, 0.0]
        self._finish(t0, odo0, max_v, max_a)
        return {"ok": True, "message": f"arrived at {[round(x, 2) for x in self.pos]}", "seconds": round(self.t - t0, 1),
                "meters": round(self.odometer - odo0, 2)}

    def _finish(self, t0: float, odo0: float, max_v: float, max_a: float) -> None:
        self.last_motion = {"max_speed": round(max_v, 4), "max_accel": round(max_a, 4),
                            "seconds": round(self.t - t0, 2), "meters": round(self.odometer - odo0, 3)}

    def rotate(self, yaw_delta_deg: float, rate_dps: float,
               on_tick: Optional[Callable[[float], None]] = None) -> dict[str, Any]:
        if self.estop:
            return {"ok": False, "message": "estop is latched; send resume first"}
        self._abort.clear()
        remaining = abs(yaw_delta_deg)
        sign = 1.0 if yaw_delta_deg >= 0 else -1.0
        while remaining > 1e-9:
            if self._abort.is_set():
                return {"ok": False, "message": "rotation HALTED by stop", "halted": True}
            step = min(rate_dps * TICK, remaining)
            self.rpy[2] = wrap_deg(self.rpy[2] + sign * step)
            remaining -= step
            self._drain(self.energy.rotate_pct_per_deg * step)
            self._tick_idle(TICK)
            if on_tick:
                on_tick(self.t)
        return {"ok": True, "message": f"yaw now {self.rpy[2]:.1f} deg"}

    # ---- discrete actions
    def undock(self) -> dict[str, Any]:
        if self.estop:
            return {"ok": False, "message": "estop is latched; send resume first"}
        if not self.docked:
            return {"ok": True, "message": "already undocked", "noop": True}
        self.docked = False
        self.pos = list(self.world.dock_approach)
        self._drain(self.energy.dock_pct)
        self._tick_idle(5.0)
        return {"ok": True, "message": "undocked to the approach point"}

    def dock(self) -> dict[str, Any]:
        if self.estop:
            return {"ok": False, "message": "estop is latched; send resume first"}
        if self.docked:
            return {"ok": True, "message": "already docked", "noop": True}
        if dist(as_vec(self.pos), self.world.dock_approach) > 0.5:
            return {"ok": False, "message": "too far from the dock approach point"}
        self.pos, self.vel, self.docked = list(self.world.dock_pose), [0.0, 0.0, 0.0], True
        self._drain(self.energy.dock_pct)
        self._tick_idle(5.0)
        return {"ok": True, "message": "docked (charging)"}

    def deploy_arm(self) -> dict[str, Any]:
        if self.arm == "deployed":
            return {"ok": True, "message": "arm already deployed", "noop": True}
        self.arm = "deployed"
        self._drain(self.energy.arm_pct)
        self._tick_idle(8.0)
        return {"ok": True, "message": "arm deployed"}

    def stow_arm(self) -> dict[str, Any]:
        if self.perched:
            return {"ok": False, "message": "cannot stow the arm while perched"}
        if self.arm == "stowed":
            return {"ok": True, "message": "arm already stowed", "noop": True}
        self.arm, self.gripper = "stowed", "open"
        self._drain(self.energy.arm_pct)
        self._tick_idle(8.0)
        return {"ok": True, "message": "arm stowed"}

    def perch(self) -> dict[str, Any]:
        if self.perched:
            return {"ok": True, "message": "already perched", "noop": True}
        near = self.world.nearest_handrail(as_vec(self.pos))
        if dist(as_vec(self.pos), near) > 0.5:
            return {"ok": False, "message": "no handrail within reach"}
        self.arm, self.gripper, self.perched = "deployed", "closed", True
        self.pos, self.vel = list(near), [0.0, 0.0, 0.0]
        self._drain(self.energy.perch_pct)
        self._tick_idle(12.0)
        return {"ok": True, "message": f"perched on the handrail at {list(near)}"}

    def unperch(self) -> dict[str, Any]:
        if not self.perched:
            return {"ok": True, "message": "not perched", "noop": True}
        self.gripper, self.perched = "open", False
        self._drain(self.energy.perch_pct)
        self._tick_idle(8.0)
        return {"ok": True, "message": "released the handrail (arm still deployed)"}

    def take_photo(self) -> dict[str, Any]:
        self.photos += 1
        self._drain(self.energy.photo_pct)
        self._tick_idle(1.0)
        return {"ok": True, "message": f"photo #{self.photos} captured (simulated, no image data)",
                "photo": {"n": self.photos, "pos": [round(x, 2) for x in self.pos], "yaw_deg": round(self.rpy[2], 1), "t": round(self.t, 1)}}

    def wait(self, seconds: float) -> dict[str, Any]:
        if self.estop:
            return {"ok": False, "message": "estop is latched; send resume first"}
        n = int(math.ceil(seconds / 1.0))
        for _ in range(n):
            self._tick_idle(min(1.0, seconds))
            seconds -= 1.0
        return {"ok": True, "message": f"waited; battery {self.battery:.1f}%"}

"""Safety limits and the (illustrative) station model.

IMPORTANT: the module boxes, keep-out boxes, dock and handrail positions below are an ILLUSTRATIVE layout in the sim's
own frame. They are NOT the real ISS coordinates and NOT NASA's Astrobee zone files. TODO: load real zones (the
nasa/astrobee repo ships keep-in / keep-out zone files for its ISS world) before comparing with any real map.
The numeric limits are conservative sim defaults chosen for this project, not NASA's flight limits.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from .geometry import Box, Vec


@dataclass(frozen=True)
class Limits:
    max_speed: float = 0.30            # m/s, hard cap on any commanded speed
    default_speed: float = 0.20        # m/s, used when the request names no speed
    max_accel: float = 0.020           # m/s^2, hard cap
    default_accel: float = 0.010       # m/s^2
    max_angular_speed_dps: float = 20.0  # deg/s
    min_battery_pct: float = 20.0      # motion/photo/perch must not start or end below this
    critical_battery_pct: float = 5.0  # only a trip back to the dock may use the reserve between critical and min
    max_wait_s: float = 600.0
    perch_radius: float = 0.5          # m, must be this close to a handrail to perch
    dock_capture_radius: float = 0.25  # m, must be this close to the dock approach point to dock
    energy_margin: float = 1.10        # safety factor on the energy estimate


@dataclass(frozen=True)
class EnergyModel:
    hover_pct_per_s: float = 0.004
    move_pct_per_m: float = 0.10
    rotate_pct_per_deg: float = 0.002
    photo_pct: float = 0.05
    arm_pct: float = 0.20
    perch_pct: float = 0.30
    dock_pct: float = 0.30
    charge_pct_per_s: float = 0.08


@dataclass(frozen=True)
class World:
    modules: tuple[Box, ...]
    keepouts: tuple[Box, ...]
    places: dict[str, Vec]
    aliases: dict[str, str]
    handrails: tuple[Vec, ...]
    dock_approach: Vec
    dock_pose: Vec
    start_battery: float = 100.0

    def module_at(self, p: Vec) -> "str | None":
        for m in self.modules:
            if m.contains(p):
                return m.name
        return None

    def keepout_at(self, p: Vec) -> "str | None":
        for k in self.keepouts:
            if k.contains(p):
                return k.name
        return None

    def keepout_on_segment(self, a: Vec, b: Vec) -> "str | None":
        for k in self.keepouts:
            if k.hits_segment(a, b):
                return k.name
        return None

    def nearest_handrail(self, p: Vec) -> Vec:
        return min(self.handrails, key=lambda h: sum((h[i] - p[i]) ** 2 for i in range(3)))


def default_world() -> World:
    modules = (
        Box("jem_kibo", (-12.0, -2.0, -2.0), (-4.0, 2.0, 2.0)),
        Box("node2_harmony", (-4.0, -2.0, -2.0), (0.0, 2.0, 2.0)),
        Box("us_lab_destiny", (0.0, -2.0, -2.0), (8.0, 2.0, 2.0)),
        Box("node1_unity", (8.0, -2.0, -2.0), (12.0, 2.0, 2.0)),
        Box("airlock_quest", (8.0, 2.0, -2.0), (12.0, 6.0, 2.0)),
    )
    keepouts = (
        Box("rack_zone_a", (2.0, 1.0, -2.0), (4.0, 2.0, 2.0)),         # off-spine equipment racks
        Box("airlock_hatch_zone", (11.0, 5.0, -2.0), (12.0, 6.0, 2.0)),  # corner around the outer hatch
    )
    places = {
        "airlock": (10.0, 4.0, 0.0),
        "kibo": (-8.0, 0.0, 0.0),
        "harmony": (-2.0, 0.0, 0.0),
        "lab": (4.0, 0.0, 0.0),
        "unity": (10.0, 0.0, 0.0),
        "rack a": (3.0, 1.5, 0.0),  # inside a keep-out zone on purpose: requests for it are refused
    }
    aliases = {
        "the airlock": "airlock", "quest": "airlock", "air lock": "airlock",
        "jem": "kibo", "japanese module": "kibo", "kibo": "kibo",
        "destiny": "lab", "us lab": "lab", "the lab": "lab", "lab": "lab",
        "node 2": "harmony", "node2": "harmony", "harmony": "harmony",
        "node 1": "unity", "node1": "unity", "unity": "unity",
        "rack a": "rack a", "rack zone": "rack a",
    }
    handrails = ((-6.0, -1.9, 0.0), (5.0, -1.9, 0.0), (9.0, 1.9, 0.0))
    return World(modules, keepouts, places, aliases, handrails,
                 dock_approach=(-10.0, 0.0, 0.0), dock_pose=(-11.0, 0.0, 0.0))

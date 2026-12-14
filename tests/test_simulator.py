import json

import pytest

from space_agent.geometry import Box
from space_agent.simulator import SimRobot, estimate_move_cost, profile_at, trapezoid


def test_starts_docked_and_full(robot, world):
    s = robot.snapshot()
    assert s["docked"] and s["battery_pct"] == 100.0 and s["pos"] == list(world.dock_pose) and s["arm"] == "stowed"


def test_cannot_fly_while_docked(robot):
    assert not robot.fly_path([(-11, 0, 0), (-9, 0, 0)], 0.2, 0.01)["ok"]


def test_flight_respects_speed_and_accel_caps(robot):
    robot.undock()
    r = robot.fly_path([(-10.0, 0.0, 0.0), (-6.0, 0.0, 0.0)], 0.2, 0.01)
    assert r["ok"] and robot.pos == [-6.0, 0.0, 0.0]
    assert robot.last_motion["max_speed"] <= 0.2 + 1e-9
    assert robot.last_motion["max_accel"] <= 0.01 + 1e-9
    assert robot.vel == [0.0, 0.0, 0.0]


def test_short_hop_is_triangular(robot):
    robot.undock()
    robot.fly_path([(-10.0, 0.0, 0.0), (-9.9, 0.0, 0.0)], 0.3, 0.01)
    assert robot.last_motion["max_speed"] < 0.3  # never reached cruise speed


def test_battery_drains_with_distance(robot):
    robot.undock()
    b0 = robot.battery
    robot.fly_path([(-10.0, 0.0, 0.0), (0.0, 0.0, 0.0)], 0.3, 0.02)
    assert robot.battery < b0 - 1.0


def test_estimate_is_close_to_what_the_sim_spends(robot):
    robot.undock()
    path = [(-10.0, 0.0, 0.0), (-2.0, 0.0, 0.0)]
    _, est = estimate_move_cost(robot.energy, path, 0.2, 0.01)
    b0 = robot.battery
    robot.fly_path(path, 0.2, 0.01)
    assert abs((b0 - robot.battery) - est) < 0.05


def test_stop_midflight_halts_and_latches(robot):
    robot.undock()
    ticks = []

    def on_tick(t):
        ticks.append(t)
        if len(ticks) == 20:
            robot.stop()

    r = robot.fly_path([(-10.0, 0.0, 0.0), (5.0, 0.0, 0.0)], 0.3, 0.02, on_tick)
    assert not r["ok"] and r.get("halted") and robot.estop
    assert -10.0 < robot.pos[0] < 5.0 and robot.vel == [0.0, 0.0, 0.0]
    assert not robot.fly_path([tuple(robot.pos), (0.0, 0.0, 0.0)], 0.2, 0.01)["ok"]  # latched
    robot.resume()
    assert robot.fly_path([tuple(robot.pos), (0.0, 0.0, 0.0)], 0.2, 0.01)["ok"]


def test_rotate_wraps_yaw(robot):
    robot.undock()
    robot.rotate(170, 20)
    robot.rotate(30, 20)
    assert robot.rpy[2] == pytest.approx(-160.0)


def test_dock_charges_over_time(robot):
    robot.undock()
    robot.battery = 50.0
    robot.dock()
    robot.wait(100)
    assert robot.battery > 50.0 + 7.0


def test_perch_requires_a_handrail(robot, world):
    robot.undock()
    assert not robot.perch()["ok"]
    robot.pos = list(world.handrails[0])
    assert robot.perch()["ok"] and robot.perched and robot.gripper == "closed"
    assert not robot.stow_arm()["ok"]
    robot.unperch()
    assert robot.stow_arm()["ok"]


def test_photo_counts(robot):
    robot.take_photo()
    assert robot.take_photo()["photo"]["n"] == 2


def test_state_roundtrip(robot):
    robot.undock()
    robot.fly_path([(-10.0, 0.0, 0.0), (-8.0, 0.0, 0.0)], 0.2, 0.01)
    d = json.loads(json.dumps(robot.to_dict()))
    other = SimRobot()
    other.load(d)
    assert other.snapshot() == robot.snapshot()


def test_trapezoid_math():
    ta, tc, vp, total = trapezoid(10.0, 0.2, 0.01)
    assert (ta, vp) == (20.0, 0.2) and total == pytest.approx(2 * ta + tc)
    s, v, _ = profile_at(10.0, ta, tc, vp, 0.01, total)
    assert s == pytest.approx(10.0) and v == pytest.approx(0.0, abs=1e-9)


def test_box_segment_hit():
    b = Box("b", (0, 0, 0), (1, 1, 1))
    assert b.hits_segment((-1, 0.5, 0.5), (2, 0.5, 0.5))
    assert not b.hits_segment((-1, 2, 0.5), (2, 2, 0.5))

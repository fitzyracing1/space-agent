"""The safety rejections. Each test names the rule it proves."""
import dataclasses

import pytest

from space_agent.agent import Agent
from space_agent.backends import SimBackend
from space_agent.commands import ALLOWLIST, Command
from space_agent.config import Limits
from space_agent.simulator import SimRobot


def codes(reply):
    return [c for r in reply.results for c in r.codes]


def airborne(agent, text="move to the lab"):
    r = agent.handle(text)
    assert all(x.ok for x in r.results), r.text


# ---- allowlist
def test_unknown_request_is_refused_not_guessed(agent):
    r = agent.handle("open the airlock hatch")
    assert r.results[0].outcome == "rejected" and "not_allowlisted" in codes(r)


@pytest.mark.parametrize("name", ["open_hatch", "fire_thrusters", "self_destruct", "shell", ""])
def test_commands_outside_the_allowlist_are_refused(agent, name):
    res = agent.run_command(Command(name, {}))
    assert res.outcome == "rejected" and "not_allowlisted" in res.codes
    assert name not in ALLOWLIST


def test_allowlist_is_exactly_the_documented_set():
    assert ALLOWLIST == {"stop", "resume", "status", "move_to", "rotate", "dock", "undock", "perch", "unperch",
                         "deploy_arm", "stow_arm", "take_photo", "wait"}


# ---- speed and acceleration (rejected, never clamped)
def test_speed_over_limit_is_rejected(agent):
    r = agent.handle("move to the lab at 2 m/s")
    assert "speed_limit" in codes(r)
    assert agent.backend.snapshot()["odometer_m"] == 0.0  # nothing moved


def test_speed_exactly_at_limit_is_allowed(agent):
    assert agent.handle("move to the lab at 0.3 m/s").results[-1].ok


def test_accel_over_limit_is_rejected(agent, world):
    cmd = Command("move_to", {"target": [-8.0, 0.0, 0.0], "accel": 0.5})
    agent.handle("undock")
    res = agent.run_command(cmd)
    assert res.outcome == "rejected" and "accel_limit" in res.codes


def test_nonpositive_speed_is_rejected(agent):
    agent.handle("undock")
    res = agent.run_command(Command("move_to", {"target": [-8.0, 0.0, 0.0], "speed": 0}))
    assert res.outcome == "rejected" and "bad_args" in res.codes


def test_angular_rate_over_limit_is_rejected(agent):
    agent.handle("undock")
    res = agent.run_command(Command("rotate", {"yaw_delta_deg": 90, "rate_dps": 90}))
    assert "angular_limit" in res.codes


def test_rotation_over_360_is_rejected(agent):
    agent.handle("undock")
    assert "bad_args" in agent.run_command(Command("rotate", {"yaw_delta_deg": 400})).codes


# ---- bounds and keep-out zones
def test_target_inside_keep_out_zone_is_rejected(agent):
    r = agent.handle("move to rack a")
    assert "keep_out" in codes(r) and r.results[-1].outcome == "rejected"


def test_target_outside_every_module_is_rejected(agent):
    r = agent.handle("move to 50, 50, 50")
    assert "out_of_bounds" in codes(r)


def test_target_just_outside_the_hull_is_rejected(agent):
    assert "out_of_bounds" in codes(agent.handle("move to 0, 2.5, 0"))  # y=2.5 is outside the lab (limit 2.0)


def test_route_crossing_a_keep_out_zone_is_rejected(world):
    # a keep-out box that blocks the whole spine of the lab: no safe route exists, so the safety layer refuses it
    from space_agent.config import World
    from space_agent.geometry import Box
    w = World(world.modules, world.keepouts + (Box("spine_block", (5.0, -2.0, -2.0), (6.0, 2.0, 2.0)),), world.places,
              world.aliases, world.handrails, world.dock_approach, world.dock_pose)
    ag = Agent(SimBackend(SimRobot(w)))
    r = ag.handle("move to 7, 0, 0")
    assert any(c in codes(r) for c in ("path_keep_out", "keep_out"))
    assert ag.backend.snapshot()["odometer_m"] == 0.0


def test_planner_routes_around_keep_out_instead_of_refusing(agent):
    # straight line to the airlock leaves the hull, so the planner goes via the spine and the move is allowed
    r = agent.handle("move to the airlock")
    assert r.results[-1].ok
    assert agent.backend.snapshot()["module"] == "airlock_quest"


def test_stale_path_is_rejected(agent):
    agent.handle("undock")
    cmd = Command("move_to", {"target": [-8.0, 0.0, 0.0], "path": [[0.0, 0.0, 0.0], [-8.0, 0.0, 0.0]]})
    assert "stale_path" in agent.run_command(cmd).codes


# ---- battery
def test_low_battery_blocks_motion(agent, robot):
    agent.handle("undock")
    robot.battery = 15.0
    r = agent.handle("move to the lab")
    assert "battery_low" in codes(r)


def test_move_that_would_end_under_the_minimum_is_rejected_up_front(agent, robot):
    agent.handle("undock")
    robot.battery = 21.0
    r = agent.handle("move to the airlock")
    assert "battery_low" in codes(r) and robot.snapshot()["odometer_m"] == 0.0


def test_low_battery_still_allows_flying_home_and_docking(agent, robot):
    agent.handle("move to the lab")
    robot.battery = 15.0
    r = agent.handle("dock")
    assert [x.ok for x in r.results] == [True, True] and robot.docked


def test_critical_battery_blocks_even_the_trip_home(agent, robot):
    agent.handle("move to the lab")
    robot.battery = 3.0
    assert "battery_low" in codes(agent.handle("dock"))


def test_photo_needs_battery_too(agent, robot):
    robot.battery = 10.0
    assert "battery_low" in codes(agent.handle("take a photo"))


def test_cannot_undock_with_a_flat_battery_then_charging_fixes_it(agent, robot):
    robot.battery = 10.0
    assert "battery_low" in codes(agent.handle("undock"))
    assert agent.handle("wait 300 seconds").results[-1].ok
    assert agent.handle("undock").results[-1].ok


# ---- STOP always wins
def test_stop_runs_even_with_a_flat_battery(agent, robot):
    robot.battery = 0.0
    r = agent.handle("stop")
    assert r.results[0].outcome == "executed" and robot.estop


def test_stop_is_never_blocked_by_the_latch(agent, robot):
    agent.handle("stop")
    assert agent.handle("stop").results[0].outcome == "executed"


def test_stop_in_a_multi_step_request_cancels_the_other_steps(agent, robot):
    r = agent.handle("move to the airlock and then take a photo, stop")
    assert r.results[0].command.name == "stop" and r.results[0].ok
    assert all(x.outcome == "superseded" for x in r.results[1:])
    assert robot.snapshot()["odometer_m"] == 0.0 and robot.photos == 0 and robot.docked


def test_motion_is_refused_while_stopped_until_resume(agent):
    agent.handle("move to the lab")
    agent.handle("halt")
    assert "stopped_latched" in codes(agent.handle("move to kibo"))
    assert "stopped_latched" in codes(agent.handle("take a photo"))
    assert agent.handle("status").results[0].ok  # reads are always allowed
    assert agent.handle("resume").results[0].ok
    assert agent.handle("move to kibo").results[-1].ok


def test_emergency_stop_from_another_thread_halts_a_move_in_flight(agent, robot):
    agent.handle("undock")
    calls = []
    real_execute = agent.backend.execute

    def execute(cmd, on_tick=None):
        def tick(t):
            calls.append(t)
            if len(calls) == 15:
                agent.emergency_stop("test: stop during flight")
        return real_execute(cmd, tick)

    agent.backend.execute = execute
    r = agent.handle("move to the lab, then take a photo")
    assert r.results[0].outcome == "failed" and "HALTED" in r.results[0].message
    assert r.results[1].outcome == "skipped" and robot.estop and robot.photos == 0
    assert robot.pos[0] < 4.0  # did not arrive


# ---- preconditions
def test_cannot_move_while_perched_without_the_auto_unperch(agent, robot):
    agent.handle("perch")
    assert robot.perched
    res = agent.run_command(Command("move_to", {"target": [0.0, 0.0, 0.0]}))
    assert "precondition" in res.codes


def test_perch_far_from_a_handrail_flies_there_first(agent, robot, world):
    r = agent.handle("perch")
    assert all(x.ok for x in r.results) and robot.perched
    assert tuple(robot.pos) in world.handrails


def test_wait_bounds(agent):
    assert "bad_args" in codes(agent.handle("wait 5000 seconds"))


def test_first_refusal_skips_the_rest_of_the_request(agent):
    r = agent.handle("move to rack a, then take a photo")
    outcomes = [x.outcome for x in r.results]
    assert outcomes[-2:] == ["rejected", "skipped"] and agent.backend.snapshot()["photos"] == 0


def test_limits_can_be_tightened(robot):
    ag = Agent(SimBackend(robot), limits=Limits(max_speed=0.05, default_speed=0.05))
    assert "speed_limit" in codes(ag.handle("move to the lab at 0.1 m/s"))

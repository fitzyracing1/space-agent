from space_agent.agent import format_status


def test_status_request(agent):
    r = agent.handle("status")
    assert r.results[0].ok and "DOCKED" in r.text and "battery 100.0%" in r.text


def test_move_to_the_airlock_undocks_first(agent, robot):
    r = agent.handle("move to the airlock")
    assert [x.command.name for x in r.results] == ["undock", "move_to"] and all(x.ok for x in r.results)
    assert robot.snapshot()["module"] == "airlock_quest" and not robot.docked


def test_take_a_photo(agent, robot):
    r = agent.handle("take a photo")
    assert r.results[0].ok and robot.photos == 1


def test_dock_brings_it_home_and_charges(agent, robot):
    agent.handle("move to the lab")
    r = agent.handle("dock")
    assert [x.command.name for x in r.results] == ["move_to", "dock"] and robot.docked
    assert tuple(robot.pos) == agent.world.dock_pose


def test_dock_when_already_docked_is_a_noop(agent):
    r = agent.handle("dock")
    assert r.results[0].ok and "already docked" in r.results[0].message


def test_multi_step_request(agent, robot):
    r = agent.handle("move to the lab, take a photo and then dock")
    assert all(x.ok for x in r.results) and robot.photos == 1 and robot.docked


def test_relative_move(agent, robot):
    agent.handle("move to the lab")
    x0 = robot.pos[0]
    agent.handle("move 1 meter forward")
    assert abs(robot.pos[0] - (x0 + 1.0)) < 1e-6


def test_rotate(agent, robot):
    agent.handle("move to the lab")
    agent.handle("turn left 90 degrees")
    assert abs(robot.rpy[2] - 90.0) < 1e-6


def test_perch_then_move_auto_unperches_and_stows(agent, robot):
    agent.handle("perch")
    r = agent.handle("move to the lab")
    assert [x.command.name for x in r.results][:3] == ["unperch", "stow_arm", "move_to"] and all(x.ok for x in r.results)
    assert not robot.perched and robot.arm == "stowed"


def test_dock_from_a_perch_works(agent, robot):
    agent.handle("perch")
    assert all(x.ok for x in agent.handle("dock").results) and robot.docked


def test_deploy_and_stow_arm(agent, robot):
    agent.handle("move to the lab")
    assert agent.handle("deploy the arm").results[0].ok and robot.arm == "deployed"
    assert agent.handle("stow the arm").results[0].ok and robot.arm == "stowed"


def test_format_status_handles_empty():
    assert format_status({}) == "status unavailable"


def test_internal_errors_do_not_crash_the_agent(agent):
    def boom(*a, **k):
        raise RuntimeError("secret internals")
    agent.backend.snapshot = boom
    res = agent.run_command(__import__("space_agent.commands", fromlist=["Command"]).Command("status"))
    assert res.outcome == "failed" and "secret" not in res.message

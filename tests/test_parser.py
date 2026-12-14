import pytest

from space_agent.parser import parse_request, split_clauses


def names(world, text):
    return [c.name for c in parse_request(world, text)]


@pytest.mark.parametrize("text,expected", [
    ("move to the airlock", ["move_to"]),
    ("dock", ["dock"]),
    ("take a photo", ["take_photo"]),
    ("status", ["status"]),
    ("stop", ["stop"]),
    ("undock", ["undock"]),
    ("perch on the handrail", ["perch"]),
    ("let go of the handrail", ["unperch"]),
    ("deploy the arm", ["deploy_arm"]),
    ("stow the arm", ["stow_arm"]),
    ("turn left 45 degrees", ["rotate"]),
    ("wait for 30 seconds", ["wait"]),
    ("resume", ["resume"]),
])
def test_single_requests(world, text, expected):
    assert names(world, text) == expected


def test_multi_step(world):
    assert names(world, "move to the lab, take a photo and then dock") == ["move_to", "take_photo", "dock"]


def test_place_and_speed(world):
    c = parse_request(world, "fly to the airlock at 0.1 m/s")[0]
    assert c.args["target"] == list(world.places["airlock"]) and c.args["speed"] == 0.1


def test_coordinates_survive_comma_splitting(world):
    (c,) = parse_request(world, "move to 1.5, -0.5, 0")
    assert c.name == "move_to" and c.args["target"] == [1.5, -0.5, 0.0]


def test_relative_move(world):
    (c,) = parse_request(world, "move 2 meters forward")
    assert c.args["by"] == [2.0, 0.0, 0.0]


def test_rotate_direction(world):
    assert parse_request(world, "turn left 30 degrees")[0].args["yaw_delta_deg"] == 30.0
    assert parse_request(world, "turn right 30 degrees")[0].args["yaw_delta_deg"] == -30.0


def test_stop_anywhere_wins_and_drops_the_rest(world):
    cmds = parse_request(world, "move to the airlock and then take a photo, stop!")
    assert cmds[0].name == "stop" and [c.name for c in cmds[1:]] == ["superseded", "superseded"]


def test_unknown_text_is_unknown(world):
    assert names(world, "open the airlock hatch") == ["unknown"]
    assert names(world, "make me a sandwich") == ["unknown"]


def test_split_clauses():
    assert split_clauses("a then b; c") == ["a", "b", "c"]

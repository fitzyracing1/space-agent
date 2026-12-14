import pytest

from space_agent.agent import Agent
from space_agent.backends import SimBackend
from space_agent.calllog import CallLog
from space_agent.config import Limits, default_world
from space_agent.simulator import SimRobot


@pytest.fixture
def world():
    return default_world()


@pytest.fixture
def robot(world):
    return SimRobot(world)


@pytest.fixture
def log(tmp_path):
    return CallLog(tmp_path / "calls.jsonl")


@pytest.fixture
def agent(robot, log):
    return Agent(SimBackend(robot), calllog=log)


def fly_to(agent, text="move to the lab"):
    """Get the robot airborne at a known place."""
    r = agent.handle(text)
    assert all(x.ok for x in r.results), r.text
    return r

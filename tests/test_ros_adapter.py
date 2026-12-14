"""The ROS adapter is a stub: off by default, and its goal mapping must match the constants read from nasa/astrobee."""
import pytest

from space_agent.commands import Command
from space_agent import ros_adapter as ra


def test_off_by_default():
    with pytest.raises(ra.BackendDisabled):
        ra.RosAstrobeeBackend()


def test_enabling_without_ros_installed_fails_cleanly():
    with pytest.raises(ra.BackendDisabled) as e:
        ra.RosAstrobeeBackend(enable=True)
    assert "rospy" in str(e.value) or "not importable" in str(e.value)


def test_action_names_match_ff_names_h():
    assert ra.ACTION_MOTION[0] == "mob/motion" and ra.ACTION_DOCK[0] == "beh/dock"
    assert ra.ACTION_PERCH[0] == "beh/perch" and ra.ACTION_ARM[0] == "beh/arm"


def test_goal_constants_match_the_action_files():
    assert (ra.MOTION_STOP, ra.MOTION_MOVE) == (0, 3)
    assert (ra.DOCK_DOCK, ra.DOCK_UNDOCK) == (1, 2)
    assert (ra.PERCH_PERCH, ra.PERCH_UNPERCH) == (1, 2)
    assert (ra.ARM_STOP, ra.ARM_DEPLOY, ra.ARM_STOW) == (0, 1, 2)


def test_goal_mapping():
    assert ra.goal_for(Command("dock")).fields["command"] == 1 and ra.goal_for(Command("dock")).action_name == "beh/dock"
    assert ra.goal_for(Command("undock")).fields["command"] == 2
    assert ra.goal_for(Command("perch")).action_type == "ff_msgs/PerchAction"
    assert ra.goal_for(Command("stop")).fields == {"command": 0}
    g = ra.goal_for(Command("move_to", {"path": [[0, 0, 0], [1, 0, 0]]}))
    assert g.action_name == "mob/motion" and g.fields["command"] == 3 and g.fields["flight_mode"] == "nominal"


def test_photo_is_an_honest_todo():
    with pytest.raises(NotImplementedError):
        ra.goal_for(Command("take_photo"))


def test_execute_uses_injected_ros_without_a_real_install():
    sent = []

    class Client:
        def __init__(self, name, typ): self.name = name
        def send_goal(self, g): sent.append(g)
        def wait_for_result(self): pass
        def cancel_all_goals(self): sent.append("cancel")

    class Msgs:
        class DockAction: pass
        class MotionAction: pass
        class DockGoal:
            def __init__(self, **kw): self.kw = kw

    class Lib: SimpleActionClient = Client

    b = ra.RosAstrobeeBackend(enable=True, rospy_module=object(), actionlib_module=Lib, ff_msgs_module=Msgs)
    assert b.execute(Command("dock")).ok
    assert sent[0].kw == {"command": 1, "berth": 1, "return_dock": False}
    assert b.stop().ok and sent[-1] == "cancel"

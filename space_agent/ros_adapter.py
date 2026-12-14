"""OPTIONAL adapter for the real NASA Astrobee flight software / simulator (https://github.com/nasa/astrobee).

*** OFF BY DEFAULT. NOT TESTED AGAINST A LIVE ROS GRAPH. ***
It needs a working ROS 1 install plus a built and sourced nasa/astrobee workspace (the ff_msgs package) and a running
Astrobee simulation (Gazebo). Nothing here runs unless you pass enable=True (CLI: --backend ros --enable-ros).
Even then it only talks to a SIMULATION you started yourself. Commanding the robots flying on the real ISS needs NASA
approval through the Astrobee Guest Science program; this project gives you no way around that.

What was checked against the nasa/astrobee sources on the develop branch (Dec 13, 2026, read from the public repo):
  * action names, from shared/ff_common/include/ff_common/ff_names.h:
        ACTION_MOBILITY_MOTION = "mob/motion"   ACTION_BEHAVIORS_DOCK = "beh/dock"
        ACTION_BEHAVIORS_PERCH = "beh/perch"    ACTION_BEHAVIORS_ARM  = "beh/arm"
  * goal constants, from communications/ff_msgs/action/{Motion,Dock,Perch,Arm}.action:
        Motion.command: STOP=0 IDLE=1 EXEC=2 MOVE=3 PREP=4 (MOVE takes states = PoseStamped[], flight_mode, reference_frame)
        Dock.command: DOCK=1 UNDOCK=2, Dock.berth: BERTH_UNKNOWN=0 BERTH_1=1 BERTH_2=2
        Perch.command: PERCH=1 UNPERCH=2
        Arm.command: ARM_STOP=0 ARM_DEPLOY=1 ARM_STOW=2 (also PAN/TILT/GRIPPER_*)
        flight modes: off, nominal, difficult, quiet, precision
  * state topics (names): "mob/state" (ff_msgs/MotionState), "beh/dock/state" (ff_msgs/DockState),
        "beh/arm/state" (ff_msgs/ArmState), "loc/pose", "hw/eps/battery/{top_left,top_right,bottom_left,bottom_right}/state"
  * ground command names in CommandConstants.msg: dock, undock, perch, unperch, simpleMove6DOF, stopAllMotion,
        deployArm, stowArm, stopArm.

NOT verified, so marked TODO below: robot namespace and topic prefixing, the message type of "loc/pose" and the battery
topics, how reference_frame should be set for MOVE, how to read battery percentage from the EPS messages, and the
exact params of the ground commands. There is NO "take a photo" command in CommandConstants.msg: cameras are driven by
setCamera / setCameraRecording / setCameraStreaming and the image sampler services, so take_photo is a TODO here.
"""
from __future__ import annotations

import importlib
from dataclasses import dataclass
from typing import Any, Callable, Optional

from .backends import ExecResult
from .commands import Command
from .config import World, default_world


class BackendDisabled(RuntimeError):
    """Raised unless the ROS adapter was explicitly enabled."""


@dataclass(frozen=True)
class GoalSpec:
    action_name: str    # relative ROS action name from ff_names.h
    action_type: str    # ff_msgs action, e.g. "ff_msgs/MotionAction"
    fields: dict[str, Any]


# values copied from the .action files named above
MOTION_STOP, MOTION_MOVE = 0, 3
DOCK_DOCK, DOCK_UNDOCK = 1, 2
BERTH_UNKNOWN, BERTH_1, BERTH_2 = 0, 1, 2
PERCH_PERCH, PERCH_UNPERCH = 1, 2
ARM_STOP, ARM_DEPLOY, ARM_STOW = 0, 1, 2
FLIGHT_MODE_NOMINAL = "nominal"

ACTION_MOTION = ("mob/motion", "ff_msgs/MotionAction")
ACTION_DOCK = ("beh/dock", "ff_msgs/DockAction")
ACTION_PERCH = ("beh/perch", "ff_msgs/PerchAction")
ACTION_ARM = ("beh/arm", "ff_msgs/ArmAction")

STATE_TOPICS = {
    "motion": ("mob/state", "ff_msgs/MotionState"),
    "dock": ("beh/dock/state", "ff_msgs/DockState"),
    "arm": ("beh/arm/state", "ff_msgs/ArmState"),
    "pose": ("loc/pose", None),                     # TODO: confirm the message type
    "battery_top_left": ("hw/eps/battery/top_left/state", None),  # TODO: confirm the message type and units
}

# ground-command (Astrobee Command API) names that correspond to our commands, from CommandConstants.msg
GROUND_COMMAND_NAMES = {"dock": "dock", "undock": "undock", "perch": "perch", "unperch": "unperch",
                        "move_to": "simpleMove6DOF", "stop": "stopAllMotion", "deploy_arm": "deployArm",
                        "stow_arm": "stowArm"}


def goal_for(cmd: Command, berth: int = BERTH_1) -> GoalSpec:
    """Pure function: our command -> the ROS action goal it corresponds to. Testable without ROS."""
    n, a = cmd.name, cmd.args
    if n == "stop":
        return GoalSpec(*ACTION_MOTION, {"command": MOTION_STOP})
    if n == "move_to":
        return GoalSpec(*ACTION_MOTION, {
            "command": MOTION_MOVE,
            "flight_mode": FLIGHT_MODE_NOMINAL,
            "reference_frame": "",  # TODO: confirm the expected frame name (Motion.action only says 'string reference_frame')
            "states": [{"position": list(p), "orientation": None} for p in a["path"][1:]],  # TODO: build geometry_msgs/PoseStamped
        })
    if n == "dock":
        return GoalSpec(*ACTION_DOCK, {"command": DOCK_DOCK, "berth": int(a.get("berth", berth)), "return_dock": False})
    if n == "undock":
        return GoalSpec(*ACTION_DOCK, {"command": DOCK_UNDOCK, "berth": BERTH_UNKNOWN, "return_dock": False})
    if n == "perch":
        return GoalSpec(*ACTION_PERCH, {"command": PERCH_PERCH})
    if n == "unperch":
        return GoalSpec(*ACTION_PERCH, {"command": PERCH_UNPERCH})
    if n == "deploy_arm":
        return GoalSpec(*ACTION_ARM, {"command": ARM_DEPLOY})
    if n == "stow_arm":
        return GoalSpec(*ACTION_ARM, {"command": ARM_STOW})
    if n == "take_photo":
        raise NotImplementedError("TODO: no 'take photo' command exists in CommandConstants.msg; use setCamera*/image sampler")
    raise NotImplementedError(f"TODO: no ROS mapping written for '{n}'")


class RosAstrobeeBackend:
    """Sends our commands to a running Astrobee ROS simulation as ff_msgs action goals. Stub: see the module docstring."""
    name = "ros"

    def __init__(self, enable: bool = False, robot_namespace: "str | None" = None, world: Optional[World] = None,
                 rospy_module: Any = None, actionlib_module: Any = None, ff_msgs_module: Any = None) -> None:
        if not enable:
            raise BackendDisabled("the ROS adapter is off by default: it needs ROS + a built nasa/astrobee workspace and a "
                                  "running Astrobee SIMULATION. Pass enable=True (CLI: --backend ros --enable-ros) to try it.")
        self.world = world or default_world()  # TODO: use the real ISS zones from the nasa/astrobee repo instead
        self.namespace = (robot_namespace or "").strip("/")  # TODO: confirm how the robot namespace prefixes ff_names topics
        try:
            self.rospy = rospy_module or importlib.import_module("rospy")
            self.actionlib = actionlib_module or importlib.import_module("actionlib")
            self.ff_msgs = ff_msgs_module or importlib.import_module("ff_msgs.msg")
        except ImportError as e:  # no ROS on this machine
            raise BackendDisabled("ROS Python packages (rospy, actionlib, ff_msgs) are not importable here: " + str(e)) from e
        self._clients: dict[str, Any] = {}

    def _topic(self, rel: str) -> str:
        return "/" + self.namespace + "/" + rel if self.namespace else "/" + rel

    def _client(self, spec: GoalSpec) -> Any:
        if spec.action_name not in self._clients:
            base = spec.action_type.split("/")[1]  # e.g. MotionAction; actionlib also generates the matching *Goal class
            self._clients[spec.action_name] = self.actionlib.SimpleActionClient(self._topic(spec.action_name),
                                                                                 getattr(self.ff_msgs, base))
        return self._clients[spec.action_name]

    def snapshot(self) -> dict[str, Any]:
        raise NotImplementedError("TODO: subscribe to mob/state, beh/dock/state, beh/arm/state, loc/pose and the EPS battery topics")

    def stop(self) -> ExecResult:
        spec = goal_for(Command("stop"))
        client = self._client(spec)
        client.cancel_all_goals()
        return ExecResult(True, "cancelled all goals on " + spec.action_name + " (TODO: also send Motion STOP and verify)")

    def execute(self, cmd: Command, on_tick: Optional[Callable[[float], None]] = None) -> ExecResult:
        spec = goal_for(cmd)
        goal_cls = getattr(self.ff_msgs, spec.action_type.split("/")[1].replace("Action", "Goal"))
        goal = goal_cls(**{k: v for k, v in spec.fields.items() if k not in ("states",)})  # TODO: attach states for MOVE
        client = self._client(spec)
        client.send_goal(goal)
        client.wait_for_result()  # TODO: timeouts, feedback, and mapping result codes to ExecResult
        return ExecResult(True, f"sent {spec.action_type} goal to {spec.action_name} (TODO: result handling)")

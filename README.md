# space-agent

**SIMULATION ONLY.** This project turns a *simulated* NASA Astrobee free-flying robot (the cube-shaped robots that float
around inside the International Space Station) into an agent: you talk to it in plain language, it turns your request
into structured commands, checks every command against safety limits, runs it on a simulator, and logs every call.

> **It cannot and does not control a real Astrobee.** Commanding the robots on the real ISS requires NASA approval
> through the **Astrobee Guest Science program**. Nothing in this repository replaces, bypasses or imitates that process.
> The optional ROS adapter only talks to a simulation you start yourself, and it is off by default.

It follows the same agent-layer pattern as [telegram-agent / almeida-telegram](https://github.com/fitzyracing1/almeida-telegram):
requests are parsed into calls, every call goes through an allowlist and safety gate, and everything lands in a
hash-chained JSONL call log. Python standard library only; pytest for the tests.

## Try it

```bash
python -m space_agent demo                       # scripted run in a throwaway simulation
python -m space_agent ask "move to the airlock"  # state persists in ./.space-agent/state.json
python -m space_agent ask "take a photo"
python -m space_agent ask "move to the lab at 2 m/s"   # refused: over the speed limit
python -m space_agent ask "stop"                 # always works, latches until "resume"
python -m space_agent ask "dock"
python -m space_agent status | calls -n 10 | verify | limits | reset | repl
pip install -e .[dev] && pytest                  # tests
```

Requests it understands: *move to the airlock / kibo / lab / harmony / unity*, *move to 1, 0.5, 0*, *move 2 meters forward*,
*at 0.1 m/s*, *dock*, *undock*, *take a photo*, *status*, *stop*, *resume*, *perch*, *let go of the handrail*,
*deploy / stow the arm*, *turn left 45 degrees*, *wait 30 seconds*. Chain them with "then", "and" or commas.
Anything else becomes an `unknown` command and is refused (it is never guessed at).

## How a request flows

```
text -> parser -> Command(name, args)            rule-based; can only produce allowlisted names or "unknown"
     -> [stop anywhere?  only the stop runs; everything else in the request is dropped]
     -> prerequisites (undock / unperch / stow arm / fly to the dock approach point), each one checked and logged too
     -> planner (straight line, else a route along the station spine)   it only PROPOSES a path
     -> SafetyChecker.check()                   allowlist -> stop -> estop latch -> bounds -> keep-out -> speed/accel -> battery -> preconditions
     -> backend.execute()                       SimBackend (default) | RosAstrobeeBackend (stub, off)
     -> CallLog.record()                        calls.jsonl, sha256 hash chain
```

## Safety limits (all enforced before anything moves; violations are rejected, never silently clamped)

| Rule | Default | Code |
|---|---|---|
| Command allowlist | 13 commands: stop, resume, status, move_to, rotate, dock, undock, perch, unperch, deploy_arm, stow_arm, take_photo, wait | `not_allowlisted` |
| **Stop always wins** | skips every check, works with a flat battery, cancels the other steps of the same request, aborts a move in flight (even from another thread via `Agent.emergency_stop()`), latches until `resume` | `stopped_latched` |
| Module bounds | every waypoint and every point along every segment must be inside a module box | `out_of_bounds`, `path_out_of_bounds` |
| Keep-out zones | no waypoint and no segment may touch a keep-out box | `keep_out`, `path_keep_out` |
| Max speed | 0.30 m/s | `speed_limit` |
| Max acceleration | 0.020 m/s^2 | `accel_limit` |
| Max rotation rate | 20 deg/s | `angular_limit` |
| Minimum battery | 20%: a move must not start below it or be estimated to end below it (10% estimate margin); 5% floor for the trip home and docking | `battery_low` |
| Preconditions | no flying while docked / perched / arm deployed; perch needs a handrail within 0.5 m; dock needs the approach point | `precondition` |

**The numbers and the station layout are illustrative sim defaults, not NASA's flight limits and not the real ISS
coordinates.** TODO: load the real keep-in / keep-out zones that ship with nasa/astrobee.

## The simulator

`space_agent/simulator.py`: pure Python, no dependencies. Position, velocity, attitude (roll/pitch/yaw), battery, dock
state (docked robots charge), a perching arm (stowed/deployed, gripper open/closed, perched). Motion follows a
trapezoidal speed profile along straight segments at a 0.1 s tick in simulated time (it never sleeps), and the battery
drains from a small energy model. Not a physics engine: no thruster model, no collisions, no sensors.

## Call log

`.space-agent/calls.jsonl`, one JSON object per line, same event fields as telegram-agent / agent-call-system / quno-calls
(`ts, method, path, route, service, callee, status, ok, kind, outcome, caller, agent_id, agent_call_id, ms`) plus
`command, args, message, reason_codes, state, request_id`, and `prev_hash`/`hash` linking the entries. Requests,
executed commands, refusals (HTTP-style 403 limit / 409 state conflict / 400 not allowlisted), stops and skipped steps are all
logged. `space-agent verify` detects edited, removed and reordered entries; keep the `anchor` it prints
(`verify --anchor <count>:<hash>`) somewhere else to also catch a cut-off tail.

## Optional: the real NASA Astrobee software (OFF by default)

`space_agent/ros_adapter.py` is a documented **stub** for [nasa/astrobee](https://github.com/nasa/astrobee). It needs ROS 1, a
built and sourced nasa/astrobee workspace (`ff_msgs`), and a running Astrobee *simulation* (Gazebo). Use it only with
`--backend ros --enable-ros`. It has **not** been run against a live ROS graph.

Checked against the nasa/astrobee `develop` branch sources on Dec 13, 2026:

| Our command | ROS action (name from `ff_names.h`) | Goal (from the `.action` file) | Ground command (`CommandConstants.msg`) |
|---|---|---|---|
| move_to | `mob/motion` `ff_msgs/MotionAction` | `command=MOVE(3)`, `states`, `flight_mode`, `reference_frame` | `simpleMove6DOF` |
| stop | `mob/motion` | `command=STOP(0)` | `stopAllMotion` |
| dock / undock | `beh/dock` `ff_msgs/DockAction` | `command=DOCK(1)/UNDOCK(2)`, `berth` 0/1/2 | `dock` / `undock` |
| perch / unperch | `beh/perch` `ff_msgs/PerchAction` | `command=PERCH(1)/UNPERCH(2)` | `perch` / `unperch` |
| deploy_arm / stow_arm | `beh/arm` `ff_msgs/ArmAction` | `command=ARM_DEPLOY(1)/ARM_STOW(2)` | `deployArm` / `stowArm` |
| status topics | `mob/state`, `beh/dock/state`, `beh/arm/state`, `loc/pose`, `hw/eps/battery/*/state` | | |

Marked **TODO** (not verified, not invented): the robot namespace prefix, the message types of `loc/pose` and the battery topics,
`reference_frame` for MOVE, building the `PoseStamped` states, result/feedback handling, and `snapshot()`. There is **no
"take a photo" command** in the Astrobee command dictionary (cameras use `setCamera*` and the image sampler), so
`take_photo` is simulator-only and raises `NotImplementedError` in the adapter.

## Layout

`space_agent/` — `agent.py` (request flow) · `parser.py` · `planner.py` · `safety.py` · `simulator.py` · `backends.py` · `ros_adapter.py` · `calllog.py` · `config.py` · `__main__.py` (CLI) · `tests/`

## License

All rights reserved, source-available for viewing only: same terms as almeida-telegram. See `LICENSE` and `NOTICE`.
Not affiliated with or endorsed by NASA; no NASA code is copied.

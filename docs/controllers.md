# Controllers, switching, homing and the Python client

How this workspace joins CRISP and KUKA FRI, and how to drive it.

## The adapter controller

The torque controllers claim the `effort` command interfaces. KUKA FRI's torque mode needs a joint position
**and** a torque overlay every cycle. `fri_position_passthrough_controller` claims the position command
interfaces and writes the position:

```text
crisp's /lbr/target_pose -> FRIPositionPassthrough (IK, held near q) -> joint position commands
joint_trajectory_controller     (REST)  -> effort interfaces -> torque overlays
cartesian_impedance_controller  (ARMED) -> effort interfaces -> torque overlays
```

`FRITorqueOnly` runs Sunrise's joint stiffness and damping at 0, so the position adds no torque: it steers
KUKA's friction compensation. The passthrough writes the IK of crisp's Cartesian target, held within
`max_gap_rad` of the measured position, and the measured position while it has no fresh target. Its
specification is [`position_source.md`](position_source.md).

The passthrough is always active. Exactly one of the two torque controllers owns the effort interfaces:
with the joint stiffness at 0 they are all that holds the arm.

## The controllers

`config/controllers.yaml`, one layout for mock and hardware:

| Controller | Type | At start |
| --- | --- | --- |
| `joint_state_broadcaster` | `joint_state_broadcaster/JointStateBroadcaster` | active |
| `estimated_wrench_interface` | `lbr_ros2_control/EstimatedWrenchInterface` | active, `hardware` only |
| `lbr_state_broadcaster` | `lbr_ros2_control/LBRStateBroadcaster` | active, `hardware` only |
| `force_torque_broadcaster` | `force_torque_sensor_broadcaster/ForceTorqueSensorBroadcaster` | active, `hardware` only |
| `pose_broadcaster`, `twist_broadcaster` | `crisp_controllers/PoseBroadcaster`, `TwistBroadcaster` | active |
| `fri_position_passthrough_controller` | `pixi_kuka_ros2/FRIPositionPassthroughController` | active |
| `joint_trajectory_controller` | `joint_trajectory_controller/JointTrajectoryController` | active: REST |
| `cartesian_impedance_controller` | `crisp_controllers/CartesianController` | inactive |

The launch activates the active ones as a group (`--activate-as-group`), so the passthrough and
`joint_trajectory_controller` take the arm in the same control cycle.

- `joint_trajectory_controller` commands `effort` from `position` and `velocity` state, as the Franka FR3's
  trajectory controller does: per joint a PD on the setpoint, `tau = p (q_d - q) + d (dq_d - dq)`, with
  `p` 100, 100, 75, 75, 40, 25, 15 Nm/rad and `d` 40, 40, 30, 30, 16, 10, 6 Nm s/rad on A1 to A7, and
  `i` 0. At activation its setpoint is the measured position, and it holds that setpoint until a
  `FollowJointTrajectory` goal on `/lbr/joint_trajectory_controller/follow_joint_trajectory` moves it.
  Nothing on this cell publishes its other input, `/lbr/joint_trajectory_controller/joint_trajectory`, so
  at REST the arm stays where it is.
- `cartesian_impedance_controller` tracks `/lbr/target_pose` at 1300 N/m and 100 Nm/rad, and holds the
  posture with the same joint impedance in its nullspace (`nullspace.stiffness` 5.0 and `damping` 2.0
  times the per-joint weights, `max_tau` 40 Nm). At activation its target is the measured pose.
- Neither compensates gravity: Sunrise compensates gravity of the arm and of the declared tool load.

`config/controllers_umi.yaml` goes on top for `tool:=umi` and moves the Cartesian endpoint to the camera.

## REST and ARMED

| State | Active | Target topics |
| --- | --- | --- |
| REST | passthrough, `joint_trajectory_controller` | none: goals on its `follow_joint_trajectory` action. Nothing publishes `/lbr/target_pose`, so the passthrough writes the measured position. |
| ARMED | passthrough, `cartesian_impedance_controller` | `/lbr/target_pose`, also the passthrough's IK target |

crisp ignores a target topic while it has more than one publisher, and so does the passthrough.

When the update of `cartesian_impedance_controller` returns an error or throws, the controller manager
deactivates it and activates `joint_trajectory_controller`, its `fallback_controllers`, in the same control
cycle: ARMED ends at REST. The passthrough's update returns no error
([`position_source.md`](position_source.md#the-law)), and nothing else could own the position command, so
it has no fallback. These are software checks on a general-purpose PC, not safety functions.

## Switching

```bash
pixi run -e jazzy python scripts/crisp_session.py --switch cartesian_impedance_controller   # ARMED
pixi run -e jazzy python scripts/crisp_session.py --switch joint_trajectory_controller      # REST
```

Both go through `safe_switch` in `scripts/kuka_crisp.py`. It refuses unless
`fri_position_passthrough_controller` is active, does nothing when the asked controller is already
active, and otherwise sends one `STRICT` switch that activates the asked controller and deactivates the
other: there is no moment with neither. The equivalent by hand:

```bash
pixi run -e jazzy ros2 control switch_controllers -c /lbr/controller_manager --strict \
  --activate cartesian_impedance_controller --deactivate joint_trajectory_controller
```

**Never deactivate a torque controller without activating the other in the same strict switch.**
With the joint stiffness at 0 nothing else holds the arm, and FRI keeps its last complete command, so an
effort interface nobody writes is not a stop.

## Free drive

Free drive is ARMED with the parameters of `config/free_drive.yaml` on `cartesian_impedance_controller`,
for kinesthetic teaching and hand-eye captures: the operator moves the arm by hand.

```bash
pixi run -e jazzy python scripts/crisp_session.py --free-drive                           # ARMED, free drive
pixi run -e jazzy python scripts/crisp_session.py --switch joint_trajectory_controller   # REST
```

`--free-drive` refuses unless the cell is at REST. It sets the file's parameters over the controller's
`set_parameters` service and then makes the usual strict switch to ARMED; crisp reads its parameters
every update. The file sets every task stiffness and the nullspace stiffness to 0. What is left is
damping, 3 N s/m and 0.3 Nm s/rad at the flange and `nullspace.damping` 0.05 times the weights (1, 1, 0.75,
0.75, 0.4, 0.25, 0.15 Nm s/rad) on the elbow's self-motion, and the joint limit repulsion, up to 22 Nm within
0.25 rad of a limit. crisp takes a task or nullspace damping of 0 or below as 2 sqrt(k), which is 0
here, so the damping is set explicitly. `variable_max_stiffness` is 0: a stiffness on
`/lbr/target_stiffness` is clamped to 0. The status line reads `ARMED, free drive` while the armed
controller's `task.k_pos_x` is 0.

`assist.gain`, 0 to 0.5, makes the arm lighter to the hand: a torque along KUKA's external torque beyond
1 Nm on A1 to A4 and 0.3 Nm on A5 to A7, at most 8 and 3 Nm. It is live, 0.25 in free drive and 0
otherwise, and also follows a load error and a contact at the fingertips. On the hardware only
([`patches/README.md`](../patches/README.md)).

```bash
pixi run -e jazzy ros2 param set /lbr/cartesian_impedance_controller assist.gain 0.3
```

Every switch to REST through `safe_switch` then sets, for exactly the keys `free_drive.yaml` names, the
values of `config/controllers.yaml` back on `cartesian_impedance_controller`, also when the cell is at
REST already. The next ARMED, also one that a policy run switches to by itself, starts with them. A
restart of the driver resets them as well.

Free drive needs the tool's load determined in Sunrise with the tool as mounted, the glove included
([`sunrise_setup.md`](sunrise_setup.md#the-tool-load)): nothing else holds the arm, and a load error is
a drift. It runs in T1 with the enabling switch held.

## Homing

```bash
pixi run -e jazzy python scripts/crisp_session.py --home
pixi run -e jazzy python scripts/crisp_session.py --home --home-file F
```

The home is `HOME_DEGREES` in `scripts/kuka_crisp.py`, `[0, 30, 0, -75, 0, 75, 0]` degrees on A1 to A7,
or the joints of `F`, a file of `scripts/capture_home.py` (`joint_names` `lbr_A1` to `lbr_A7` and
`position` in radians).

`--home` goes to REST first if the arm is armed, free drive included. It then sends one `FollowJointTrajectory` goal to
`joint_trajectory_controller`: a single point at the home, positions only, with `time_from_start` the
largest joint delta over `--speed` (10 deg/s). The controller interpolates linearly from the measured
joints, so no joint's setpoint moves faster than that. `--home` waits for the result, at most the move's
time plus 10 s, prints it and the final error per joint, and exits with 1 when a joint is more than 5 deg
from the home.

The controller has no position tolerance: a goal succeeds once every joint is slower than 0.02 rad/s
after the move's time, and a joint short of the home is reported, not aborted. When the arm has not come
to rest 5 s after the move's time (`constraints.goal_time`), the goal aborts and the controller holds the
measured position. After a goal that succeeded it holds the home. The arm stays at REST either way.

Run it in T1 with the enabling switch held for the whole move and the workspace clear. Releasing the
switch mid-move ends the FRI session. On the mock the arm does not move under torque commands, so there
the goal succeeds at the move's time and the final error is the whole delta.

## Command limits are disabled on purpose

Jazzy's outer command limiter (`enforce_command_limits`) is disabled in **both** mock and hardware. It
throws `St19bad_optional_access` on the first update cycle, when a command interface optional is still
empty, and the controller manager responds by deactivating the offending controller:

```text
Caught exception of type : St19bad_optional_access while updating
controller 'fri_position_passthrough_controller': bad optional access
Deactivating controllers : [ fri_position_passthrough_controller ]
```

On hardware that means losing the position passthrough at the instant FRI reaches `COMMANDING_ACTIVE`.
`config/hardware_overrides.yaml` keeps it disabled on hardware. LBR-Stack's `safe_stop` command guard is a
separate mechanism and checks every command.

## The CRISP Python client

The workspace exports `config/` through `CRISP_CONFIG_PATH` and provides a client profile for this arm in
`config/robots/iiwa14_r820.yaml`. With either mock or hardware bringup running:

```python
from crisp_py.robot import Robot

robot = Robot.from_yaml("iiwa14_r820")
robot.wait_until_ready()

print(robot.joint_values)
print(robot.end_effector_pose)
```

The client works in `/lbr` and uses `lbr_link_0` to `lbr_link_ee`, matching the broadcasters and
controllers here.

A `Robot` that is not read-only publishes `/lbr/target_pose` and `/lbr/target_joint` at 50 Hz from the
pose and joints it first saw. Beside another publisher on a topic, crisp and the passthrough ignore every
target on it. Use one commanding client at a time.

crisp_py's `Robot.home()` and its `ControllerSwitcherClient` are not for this cell:

- the switcher deactivates every active controller not ending in `broadcaster` unless it is explicitly
  held, which would drop `fri_position_passthrough_controller`, and it sends `BEST_EFFORT`, which reports
  success after a partial switch;
- `home()` switches to `joint_trajectory_controller` through that switcher.

Use `scripts/kuka_crisp.py` instead:

```python
import sys; sys.path.insert(0, "scripts")
from kuka_crisp import free_drive, safe_switch

safe_switch(node, "cartesian_impedance_controller")   # an rclpy node; ARMED
free_drive(node)                                      # from REST: ARMED, free drive
safe_switch(node, "joint_trajectory_controller")      # REST
```

# Controllers, switching, homing and the Python client

How this workspace joins CRISP and KUKA FRI, and how to drive it.

## The adapter controller

CRISP's controllers claim the `effort` command interfaces. KUKA FRI's torque mode needs a joint position
**and** a torque overlay every cycle. `fri_position_passthrough_controller` claims the position command
interfaces and writes the position:

```text
crisp's /lbr/target_pose -> FRIPositionPassthrough (IK, held near q) -> joint position commands
joint_impedance_controller      (REST)  -> effort interfaces -> torque overlays
cartesian_impedance_controller  (ARMED) -> effort interfaces -> torque overlays
```

`FRITorqueOnly` runs Sunrise's joint stiffness and damping at 0, so the position adds no torque: it steers
KUKA's friction compensation. The passthrough writes the IK of crisp's Cartesian target, held within
`max_gap_rad` of the measured position, and the measured position while it has no fresh target. Its
specification is [`position_source.md`](position_source.md).

The passthrough is always active. Exactly one of the two crisp controllers owns the effort interfaces:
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
| `joint_impedance_controller` | `crisp_controllers/CartesianController` | active: REST |
| `cartesian_impedance_controller` | `crisp_controllers/CartesianController` | inactive |

The launch activates the active ones as a group (`--activate-as-group`), so the passthrough and
`joint_impedance_controller` take the arm in the same control cycle.

- `joint_impedance_controller` has zero task gains and the nullspace projector `none`, so its nullspace
  term is the whole law: a joint impedance on crisp's joint target `/lbr/target_joint`, 100, 100, 75, 75,
  40, 25, 15 Nm/rad and 40, 40, 30, 30, 16, 10, 6 Nm s/rad on A1 to A7. At activation its target is the
  measured position.
- `cartesian_impedance_controller` tracks `/lbr/target_pose` at 1300 N/m and 60 Nm/rad, and holds the
  posture with the same joint impedance in its nullspace (`nullspace.stiffness` 5.0 and `damping` 2.0
  times the per-joint weights, `max_tau` 40 Nm). At activation its target is the measured pose.
- Both run with `use_gravity_compensation: false`: Sunrise compensates gravity of the arm and of the
  declared tool load.

`config/controllers_umi.yaml` goes on top for `tool:=umi` and moves the Cartesian endpoint to the camera.

## REST and ARMED

| State | Active | Target topics |
| --- | --- | --- |
| REST | passthrough, `joint_impedance_controller` | `/lbr/target_joint`. Nothing publishes `/lbr/target_pose`, so the passthrough writes the measured position. |
| ARMED | passthrough, `cartesian_impedance_controller` | `/lbr/target_pose`, also the passthrough's IK target |

crisp ignores a target topic while it has more than one publisher, and so does the passthrough.

When the update of `cartesian_impedance_controller` returns an error or throws, the controller manager
deactivates it and activates `joint_impedance_controller`, its `fallback_controllers`, in the same control
cycle: ARMED ends at REST. The passthrough's update returns no error
([`position_source.md`](position_source.md#the-law)), and nothing else could own the position command, so
it has no fallback. These are software checks on a general-purpose PC, not safety functions.

## Switching

```bash
pixi run -e jazzy python scripts/crisp_session.py --switch cartesian_impedance_controller   # ARMED
pixi run -e jazzy python scripts/crisp_session.py --switch joint_impedance_controller       # REST
```

Both go through `safe_switch` in `scripts/kuka_crisp.py`. It refuses unless
`fri_position_passthrough_controller` is active, does nothing when the asked controller is already
active, and otherwise sends one `STRICT` switch that activates the asked controller and deactivates the
other: there is no moment with neither. The equivalent by hand:

```bash
pixi run -e jazzy ros2 control switch_controllers -c /lbr/controller_manager --strict \
  --activate cartesian_impedance_controller --deactivate joint_impedance_controller
```

**Never deactivate a crisp torque controller without activating the other in the same strict switch.**
With the joint stiffness at 0 nothing else holds the arm, and FRI keeps its last complete command, so an
effort interface nobody writes is not a stop.

## Homing

```bash
pixi run -e jazzy python scripts/crisp_session.py --home
pixi run -e jazzy python scripts/crisp_session.py --home --home-file F
```

The home is `HOME_DEGREES` in `scripts/kuka_crisp.py`, `[0, 30, 0, -75, 0, 75, 0]` degrees on A1 to A7,
or the joints of `F`, a file of `scripts/capture_home.py` (`joint_names` `lbr_A1` to `lbr_A7` and
`position` in radians).

`--home` goes to REST first if the arm is armed. It then publishes `sensor_msgs/JointState` targets,
position and velocity, on `/lbr/target_joint` at 50 Hz, ramped linearly from the measured joints to the
home so that no joint moves faster than `--speed` (10 deg/s). `joint_impedance_controller` tracks them.
It then holds the home target until every joint is within 1 deg or 5 s pass, prints the final error per
joint, and exits with 1 when the tolerance was not reached. The arm stays at REST on the home target.

It refuses when another node already publishes on `/lbr/target_joint`: crisp would ignore the ramp. It
publishes nothing on `/lbr/target_pose`.

Run it in T1 with the enabling switch held for the whole move and the workspace clear. Releasing the
switch mid-move ends the FRI session. On the mock the arm does not move under torque commands, so there
the ramp runs and the final error stays.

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
- `home()` moves through a `joint_trajectory_controller`, which this stack does not have.

Use `scripts/kuka_crisp.py` instead:

```python
import sys; sys.path.insert(0, "scripts")
from kuka_crisp import safe_switch

safe_switch(node, "cartesian_impedance_controller")   # an rclpy node; ARMED
safe_switch(node, "joint_impedance_controller")       # REST
```

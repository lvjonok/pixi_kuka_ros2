# KUKA LBR iiwa 14 R820 + CRISP with Pixi

The ROS 2 driver stack of a KUKA LBR iiwa 14 R820, in one pixi environment (Jazzy from RoboStack): the arm
over KUKA's Fast Robot Interface with [`lbr_fri_ros2_stack`](https://github.com/lbr-stack/lbr_fri_ros2_stack),
torque control with [`crisp_controllers`](https://github.com/learnsyslab/crisp_controllers), and one
controller of its own that joins them.

The cabinet runs one Sunrise application, [`FRITorqueOnly`](sunrise/src/lbr_fri_ros2/FRITorqueOnly.java):
FRI in `TORQUE` client command mode with Sunrise's joint stiffness and damping at 0 on every joint. Sunrise
compensates gravity of the arm and of the declared tool load and adds the torque crisp writes. Nothing else
holds the arm. FRI also takes a joint position every cycle; with the stiffness at 0 it adds no torque and
only steers KUKA's friction compensation. `fri_position_passthrough_controller` writes it: the IK of
crisp's Cartesian target, held within a small gap of the measured position, or the measured position when
there is no fresh target.

The stack is in one of two states. The passthrough is active in both.

| State | Active | What holds the arm |
| --- | --- | --- |
| REST | `fri_position_passthrough_controller`, `joint_trajectory_controller` | a joint PD on the effort interfaces, 100/100/75/75/40/25/15 Nm/rad, on the trajectory controller's setpoint |
| ARMED | `fri_position_passthrough_controller`, `cartesian_impedance_controller` | crisp's Cartesian impedance on `/lbr/target_pose`, with the same joint impedance in its nullspace |

It comes up at REST. At REST the trajectory controller holds the position it measured when it was
activated, and the arm moves only on a `FollowJointTrajectory` goal. A switch is one strict switch that activates one torque controller and deactivates the
other in the same call, so there is no moment with neither. When the update of
`cartesian_impedance_controller` fails, the controller manager deactivates it and activates
`joint_trajectory_controller` in the same control cycle (`fallback_controllers` in
`config/controllers.yaml`): ARMED ends at REST.

> Every step that moves the arm belongs in T1 with the enabling switch held.

## Quick start (no robot needed)

```bash
pixi run -e jazzy setup           # clone sources and build; slow the first time
pixi run -e jazzy mock-loopback   # mock hardware bringup, DDS on loopback
pixi run -e jazzy session         # second terminal: controllers, joints, pose
```

That exercises package discovery, URDF names, parameters, and claimed interfaces without a cabinet. It
does not reproduce KUKA dynamics: the mock arm does not move under torque commands.

## Tasks

All run as `pixi run -e jazzy <task>`. Arbitrary commands work too, for example
`pixi run -e jazzy ros2 topic hz /lbr/joint_states`.

| Task | What it does | Moves the arm? |
| --- | --- | --- |
| `setup` | Import sources and build. Idempotent. | no |
| `sources` / `build` | The two halves of `setup`. | no |
| `test-controllers` | Rebuild this package with tests on and run its gtests (the passthrough's law). Run `build` first. | no |
| `test-scripts` | pytest of `scripts/kuka_crisp.py`'s switch, free drive's parameters and homing goal, no ROS graph. | no |
| `mock` | Mock hardware bringup, no cabinet required. | no |
| `mock-loopback` | As `mock`, DDS pinned to loopback for single-host use. | no |
| `mock-umi` | Mock bringup with the UMI, on loopback. | no |
| `hardware` | Real FRI bringup. Requires `FRITorqueOnly` on the smartPAD. | it opens the FRI session and holds the arm at REST |
| `hardware-umi` | As `hardware`, with the UMI in the description and the Cartesian endpoint at `lbr_umi_camera`. | as `hardware` |
| `controllers` / `interfaces` | List controllers / hardware interfaces. | no |
| `session` | `scripts/crisp_session.py` with DDS on loopback: controller states, joints, end-effector pose. | no |

`scripts/set_ros_env.sh` sets the environment of every task: CycloneDDS, and `ROS_DOMAIN_ID` 42 unless it
is set already. Against the hardware stack run the session as `pixi run -e jazzy python
scripts/crisp_session.py`, on the shell's domain and network; its options:

| Option | What it does | Moves the arm? |
| --- | --- | --- |
| (none) | Controllers, REST, ARMED or ARMED in free drive, joints against the home, end-effector position. | no |
| `--switch cartesian_impedance_controller` | REST to ARMED, one strict switch. | no, but crisp's Cartesian impedance takes the arm |
| `--free-drive` | From REST: `config/free_drive.yaml` on `cartesian_impedance_controller`, then the switch to ARMED. | no, but nothing holds the arm then: a hand moves it |
| `--switch joint_trajectory_controller` | ARMED to REST, one strict switch, then `controllers.yaml`'s values for the keys of `free_drive.yaml`. | no, but the trajectory controller takes the arm where it stands |
| `--home [--home-file F] [--speed DEG_S]` | **MOVES THE ARM** to the home joints at REST. | **yes** |

## Bringing up the real robot

Work through these in order. Each links to the detail.

**1. Match the FRI version.** The client SDK must exactly match the FRI version in Sunrise.OS. This
workspace defaults to 1.17 and adds a manifest for it, since LBR-Stack does not ship one on Jazzy.
→ [`docs/fri_version.md`](docs/fri_version.md)

**2. Build.**

```bash
FRI_CLIENT_VERSION=1.17 pixi run -e jazzy setup
```

**3. Set up the network.** Put the workstation on the cabinet's X66 subnet with the address
`172.31.1.148`, and give the cabinet no gateway. The cabinet does not answer `ping`, so ARP is the
reachability test.
→ [`docs/sunrise_setup.md`](docs/sunrise_setup.md#network-layout)

**4. Install `FRITorqueOnly` on the cabinet,** by a sync of applications from Sunrise.Workbench, with the
`FTSensor` tool's load data determined for the tool as mounted.
→ [`docs/sunrise_setup.md`](docs/sunrise_setup.md#procedure)

**5. Clear the list before FRI starts.** Position referencing, safety configuration, operating mode, tool
and load data.
→ [`docs/commissioning_protocol.md`](docs/commissioning_protocol.md#before-fri-starts)

**6. Start the stack.** Start `FRITorqueOnly` on the smartPAD, unless it still runs, and the stack on the
PC, in a tmux session so that it outlives the shell:

```bash
pixi run -e jazzy hardware
pixi run -e jazzy python scripts/crisp_session.py   # second shell: verify before anything else
```

Either may come first: the application waits for the client, and the stack waits up to 600 s for the
application. The stack comes up at REST: the broadcasters, the passthrough and `joint_trajectory_controller`
are activated together, `cartesian_impedance_controller` is loaded inactive. Stop if positions are not
finite, the FRI session is not `COMMANDING_ACTIVE`, or the external torque check fails. The driver checks
the estimated external torque once, when FRI starts commanding, against 2 Nm
(`config/lbr_system_config.yaml`): a tool passes only with its load declared in Sunrise. Declare the load;
do not raise the limit.

**7. Move to home.** In T1, enabling switch held, workspace clear:

```bash
pixi run -e jazzy python scripts/crisp_session.py --home
pixi run -e jazzy python scripts/crisp_session.py --home --home-file F   # a home from capture_home.py
```

From ARMED it goes to REST first. It sends `joint_trajectory_controller` one point at the home, timed so
that no joint moves faster than 10 deg/s, waits for the result, and prints the final error per joint; an
error above 1 deg is reported.
→ [`docs/controllers.md`](docs/controllers.md#homing)

**8. Arm, and go back to REST.**

```bash
pixi run -e jazzy python scripts/crisp_session.py --switch cartesian_impedance_controller
pixi run -e jazzy python scripts/crisp_session.py --switch joint_trajectory_controller
```

Each is one strict switch. Never deactivate a torque controller without activating the other in the
same switch: with the joint stiffness at 0, nothing holds the arm without one.
→ [`docs/controllers.md`](docs/controllers.md)

Releasing the enabling switch ends the FRI session and every controller on it. The stack is then started
again from step 6.

**9. Move the arm by hand,** for kinesthetic recording or a hand-eye capture. First, with the glove
mounted, determine its load on the `FTSensor` tool in Sunrise: in free drive nothing else holds the arm,
and a load error is a drift ([`docs/sunrise_setup.md`](docs/sunrise_setup.md#the-tool-load)). In T1,
enabling switch held, workspace clear, from REST:

```bash
pixi run -e jazzy python scripts/crisp_session.py --free-drive                            # free drive
pixi run -e jazzy python scripts/handeye_capture.py --out DIR                             # board views
pixi run -e jazzy python scripts/handeye_solve.py DIR                                     # the camera's pose
pixi run -e jazzy python scripts/crisp_session.py --switch joint_trajectory_controller   # REST
```

`scripts/handeye_capture.py` refuses unless the cell is in free drive and moves nothing. Per view the
operator moves the arm and presses Enter; once the joints are still it saves the sharpest of three
frames of `/yubi_glove/image/compressed` with the joints, if the whole checkerboard is in it (12x9 squares
of 30 mm; `--board-*` for another). `scripts/handeye_solve.py` needs no ROS and writes `DIR/result.yaml`:
the camera in `lbr_link_ee` and its fisheye lens. It also says how much zero offsets of A2 to A6 would
reduce the error on views left out of the fit; `flange` is without them.
→ [`docs/controllers.md`](docs/controllers.md#free-drive)

## How it fits together

The torque controllers claim the `effort` command interfaces. FRI's torque mode needs positions *and*
torque overlays every cycle:

```text
crisp's /lbr/target_pose -> FRIPositionPassthrough (IK, held near q) -> joint position commands
joint_trajectory_controller     (REST)  -> effort interfaces -> torque overlays
cartesian_impedance_controller  (ARMED) -> effort interfaces -> torque overlays
```

At REST nothing publishes `/lbr/target_pose`, and the passthrough writes the measured position.
→ [`docs/controllers.md`](docs/controllers.md), [`docs/position_source.md`](docs/position_source.md)

## Documentation

| Document | Covers |
| --- | --- |
| [`fri_version.md`](docs/fri_version.md) | Choosing and pinning the FRI client SDK version |
| [`sunrise_setup.md`](docs/sunrise_setup.md) | Installing `FRITorqueOnly`, the tool load, network requirements, X66 reachability debugging |
| [`commissioning_protocol.md`](docs/commissioning_protocol.md) | Position referencing, operating modes and safety configuration, the list before FRI starts, recorded failure modes |
| [`controllers.md`](docs/controllers.md) | The controllers, REST and ARMED, switching, homing, the CRISP Python client |
| [`position_source.md`](docs/position_source.md) | What the passthrough writes into the FRI position field: its parameters, law and state |
| [`remote_access.md`](docs/remote_access.md) | Running the bringup over SSH |

## The UMI

With the UMI bolted to the flange, `pixi run -e jazzy hardware-umi` launches the same stack with
`iris_robots_description`'s `iiwa14_umi.urdf.xacro` (pinned in `scripts/import_sources.sh`) and
`config/controllers_umi.yaml` on top of `config/controllers.yaml`:

- `/lbr/current_pose`, `/lbr/current_twist` and `/lbr/target_pose` are of the wrist camera,
  `lbr_umi_camera`, not of the flange, and the passthrough's IK solves for that frame. Nothing that speaks
  `lbr_link_ee` may command `/lbr/target_pose` then: it would put the camera where it meant the flange,
  about 90 mm and 25 deg away.
- The wrench is estimated at `lbr_umi_tweezer_tip`, and its force thresholds are zero.
- The Cartesian gains are those of `controllers_umi.yaml`, and `limit_error` is off.

The camera frame is the CAD value of the description, not a hand-eye measurement.

## License

Apache-2.0. See [`LICENSE`](LICENSE).

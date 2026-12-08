# What the FRI position field carries

In `TORQUE` client command mode FRI sends a joint position and a torque every cycle. Sunrise adds the
torque on top of its joint impedance law around that position. `FRITorqueOnly` runs that law with
stiffness 0 and damping 0 ([`sunrise_setup.md`](sunrise_setup.md#joint-stiffness-and-damping-zero)), so
the position adds no torque. It steers KUKA's friction compensation, which acts toward the commanded
position and switches off while the arm sits at it. FRI needs a position every cycle, so
`fri_position_passthrough_controller` is always active.

Friction compensation is on for a joint whose commanded position is more than about 0.005 deg from the
measured one. Below that A1 to A5 stick by 1 to 2 Nm at standstill; above it the joint torque follows the
commanded one to about 0.1 Nm, with the gap on either side (bags of 2026-12-03).

The passthrough writes the differential IK of crisp's Cartesian target, `/lbr/target_pose`, held within a
bounded gap of the measured position. While the cell is ARMED, friction compensation so leads the arm
toward where crisp's torque is taking it.

Without a target it can use, the position is the measured one plus `idle_gap_rad`. That is the case

- at REST, where nothing publishes `/lbr/target_pose`;
- from an activation until the first target arrives;
- when the newest target is older than `target_timeout_s`;
- while `/lbr/target_pose` has a second publisher: every target is then ignored, as crisp ignores it, and
  the last one taken goes stale;
- when the kinematics are missing: no robot description, a frame that is not in it, or a `base_frame`
  that is not the model's world.

A target that is not finite is dropped, and the last good one stays in use until it is stale.

## Parameters

All are parameters of `fri_position_passthrough_controller`. They are read when the controller is
configured and again at every activation, `idle_gap_rad` at once. An activation logs the frames, the
topic, the filter, the timeout, the damping, the nullspace gain and the margin it took; the per-joint parameters are read with
`ros2 param get`. A value that fails validation fails the activation; the controller stays configured
and activates once the value is put right.

| Parameter | Type | Default | Meaning |
| --- | --- | --- | --- |
| `joints` | string[] | | The arm's joints, `lbr_A1` to `lbr_A7`. |
| `target_topic` | string | `target_pose` | A `geometry_msgs/PoseStamped` topic, relative to the controller's namespace, so `/lbr/target_pose`, the one `cartesian_impedance_controller` reads. |
| `end_effector_frame` | string | `lbr_link_ee` | The frame the IK solves for. It must be crisp's `end_effector_frame`. `config/controllers_umi.yaml` sets both to `lbr_umi_camera`. |
| `base_frame` | string | `lbr_link_0` | The frame the target is given in. crisp reads the target in the model's world frame, so `base_frame` must coincide with the world, as it does in `iiwa14.xacro`. |
| `target_filter` | double | `0.9` | Weight of the previous filtered target per update, as crisp's `filter.target_pose`. |
| `target_timeout_s` | double | `0.1` | With no new target for this long the target is stale: the output goes back to the measured position until a target arrives, and the IK then starts again from the measured position. |
| `ik_damping` | double | `0.01` | The lambda of the damped least squares. |
| `nullspace_gain` | double | `0.05` | Pull of q_ik per update toward the posture, in the nullspace of the Jacobian. The posture is where the arm stood when the first target after an activation or a stale period arrived. |
| `joint_limit_margin_rad` | double | `0.05` | q_ik stays this far inside the description's position limits. A margin that leaves no range fails the activation. |
| `max_joint_step_rad` | double[7] | `0.004` each | Limit on the change of the output per update: 2 rad/s at 500 Hz. It gives way to the gap clamp. |
| `max_gap_rad` | double[7] | `0.05, 0.05, 0.05, 0.04, 0.025, 0.025, 0.015` | Per joint, the output stays within this of the measured position. |
| `idle_gap_rad` | double | `0.0` | Added to the measured position of every joint while there is no target, so that friction compensation stays on at REST and in free drive. 0 to 0.005, also set while the controller runs. |

The defaults are also the values of `config/controllers.yaml`, which sets `idle_gap_rad` to 0.002.

## The law

Per update, with dt from the controller manager (2 ms):

1. The newest target is filtered: position by linear interpolation, orientation by slerp, with weight
   `target_filter` on the previous filtered value. The first target after an activation or after a stale
   period starts the filter, and `q_ik` and the posture start at the measured position.
2. A differential IK is integrated on its own `q_ik`, never on the measured position:
   `e = [p_target - p(q_ik); log3(R_target R(q_ik)^T)]` in base axes, with pinocchio's
   `LOCAL_WORLD_ALIGNED` Jacobian of `end_effector_frame` at `q_ik`;
   `dq = J^T (J J^T + lambda^2 I)^-1 e + (I - J^+ J) nullspace_gain (q_posture - q_ik)`;
   `q_ik += dq`, then `q_ik` is clamped inside the position limits less the margin.
3. The output is `q_ik` clamped per joint to `max_gap_rad` around the measured position, then to
   `max_joint_step_rad` from the previous output, then to the gap again. The gap has the last word: when
   the arm moves faster than the step limit, the step limit gives way, and `gap_clamped` and
   `step_clamped` are both set.
4. On a stale target, missing kinematics, a period that is not positive and finite or an IK result that
   is not finite, the output is the measured position, reached at the step limit and within the gap, with
   a throttled warning.

At activation `q_out`, `q_ik` and the posture are the measured position, and the filtered target and the
target buffer are cleared: a target published before the activation is never used.

The update returns no error. A joint whose position state is not finite keeps its last finite value, a
command it cannot write is logged, and it goes on. At activation a position it cannot read or a command
it cannot write is a `FAILURE`: the controller stays configured and can be activated again. Nothing else
can own the FRI position command, so the passthrough has no fallback controller.

## State

`/lbr/fri_position_passthrough_controller/state` is a `std_msgs/Float64MultiArray`, published every update
while the controller is active. `layout.dim[0].label` names its 36 values:

```text
[0]      stale            1 while there is no fresh target (the output is the measured position)
[1:8]    q_meas[7]
[8:15]   q_ik[7]
[15:22]  q_out[7]         what went into the position command
[22:29]  gap_clamped[7]   1 where the gap clamp cut q_out in this update
[29:36]  step_clamped[7]  1 where max_joint_step_rad cut it
```

## Looking at it

```bash
pixi run -e jazzy ros2 param dump /lbr/fri_position_passthrough_controller
pixi run -e jazzy ros2 param get /lbr/fri_position_passthrough_controller max_gap_rad
pixi run -e jazzy ros2 topic echo --once /lbr/fri_position_passthrough_controller/state
```

On the mock the same commands take `ROS_DOMAIN_ID=77 CYCLONEDDS_URI=file://$PWD/config/cyclonedds_loopback.xml`
in front.

## Safety

- With the joint stiffness 0 the gap is not a torque bound. It bounds how far the friction-compensation
  steering may lead the arm. lbr_fri_ros2's command guard checks position limits, measured velocity and
  torque, not `|q_cmd - q|`; the gap clamp is software on this PC.
- The steering points toward the IK of `/lbr/target_pose`, so the passthrough leads the arm only for the
  controller that follows that topic. At REST nothing publishes the target and the output is the measured
  position.
- The nullspace pull goes toward where the arm stood when the targets began; the arm's elbow is set by
  crisp's own nullspace term. A lasting difference larger than the gap shows as `gap_clamped` on A1 and
  A3, or A5 and A7, while the pose error is small.
- crisp starts its filtered target at the measured pose and ramps every new target in. The passthrough's
  filter starts on the first target after an activation or a stale period, so after a pause longer than
  `target_timeout_s` its IK jumps to the new target while crisp ramps over about 20 ms. The difference
  stays within the gap and step bounds.

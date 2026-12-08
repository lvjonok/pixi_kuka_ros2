# Patches

`scripts/import_sources.sh` clones the sources at the pins in `repos/repos-fri-1.17.yaml` and
puts these diffs on them with `git apply`. A checkout that already has them is left alone.

## lbr_fri_ros2-velocity-guard-per-cycle.patch

Safety. `lbr_fri_ros2`'s command guard checks each joint's speed against its limit from the change
in measured position since the last cycle. Upstream saves the position only on a cycle that
passes, so after one trip the speed is measured from a position that no longer moves, and every
later cycle fails. A failed cycle sends the neutral command, zero torque in torque mode, and
under `FRITorqueOnly` (Sunrise stiffness and damping 0) the arm then floats on gravity
compensation with nothing to slow it. The patch saves the position on every cycle, so a trip lasts
only while a joint is over its limit.

# Patches to crisp_controllers

`crisp_controllers` is cloned at `0279dc8` and these seven diffs go on it in the order below. Each
one applies on the one before it. All seven change `CartesianController`; the second and the
fourth change `CartesianAdmittanceController` as well.

## 1. crisp_controllers-introspection.patch

The controller publishes nothing, so ros2_control introspection is how its terms are read.
Upstream registers `tau_task`, `tau_desired`, `error`, `target_*`, `q_target` and `q_ref` behind
`enable_introspection`.

- The patch registers the rest of the control law: `q_filtered`, `dq_filtered`, `dq_ref`,
  `tau_nullspace`, `tau_secondary`, `tau_joint_limits`, `tau_wrench`, `tau_friction`,
  `tau_coriolis`, `tau_gravity`, `desired_position_*`, `desired_orientation_*` and
  `target_wrench_*`. They are members the controller already updates, so the realtime loop does
  no more work.
- Upstream registers `tau_desired` and `tau_joint_limits` by the address of an Eigen vector that
  is later assigned by value, which frees the buffer the address points into: those two
  channels then publish freed memory. The patch copies both into arrays that stay in place and
  registers those.

Registration runs in `on_configure` and the entries publish only while the controller is
active, so `enable_introspection` is set in `config/controllers.yaml`; setting it on a
configured controller does nothing.

## 2. crisp_controllers-activate-clears-targets.patch

Safety. The target subscriptions live from `on_configure`, and upstream clears the
new-target flags only there. A pose, joint or wrench target published while the controller is
inactive then survives activation and replaces the measured pose `on_activate` has just
latched: on the first update the arm is driven to a stale target. A crisp_py `Robot` publishes
its target at 50 Hz from the pose it started at, so any client that stays connected across a
joint move leaves such a target behind.

The patch clears the pose, joint and wrench flags and zeroes the wrench target in
`on_activate`. A target that arrives after activation is applied as before.

## 3. crisp_controllers-rotational-stiffness-ceiling.patch

`variable_max_stiffness.rotational` clamps `task.k_rot_*`, and upstream validates it to
[0, 100] Nm/rad. The patch raises the bound to 1000. `config/controllers_umi.yaml` sets 250,
outside upstream's bound.

## 4. crisp_controllers-activate-zeroes-torque.patch

Safety. `tau_previous` seeds the torque-rate limit and the output filter, and upstream zeroes
it only in `on_configure`, so an activation starts from the torque the last one ended on and
the filter replays it for tens of milliseconds: the arm moves at the moment it is armed. The
patch zeroes it in `on_activate`. Zero is the neutral overlay, because Sunrise compensates
gravity under the FRI torque overlay.

## 5. crisp_controllers-target-twist.patch

The task law damps against the measured twist as if the target stood still,
`J^T (K e - D J dq)`, so a target moving at v is tracked (D/K) v behind it: 123 ms at
K 1300 / D 160. The patch subscribes to `target_twist` (`geometry_msgs/TwistStamped`, the name
set by `topics.target_twist`): the velocity of the target pose of `end_effector_frame`, linear
of its origin and angular, both in the axes `target_pose` is given in. The law becomes
`J^T (K e + D (v_ref - J dq))`, and `J^T Mx (...)` the same way under `use_operational_space`.
With `use_local_jacobian` both parts are rotated into the end effector's axes, as `J dq` is.

A twist older than `target_twist_timeout` (0.05 s by the controller's clock at receipt) counts
as zero, a non-finite one is ignored, and `on_activate` clears it, so with no publisher the law
is upstream's. The introspection channels `target_twist_*` hold the twist the law used, in the
Jacobian's axes.

## 6. crisp_controllers-external-torque-assist.patch

A torque in the direction of the external torque, `assist.gain` times what of it exceeds
`assist.deadband` per joint, at most `assist.max_torque`: to a hand that pushes the arm, less
inertia. The external torque is the joints' state interface named `assist.state_interface`; empty,
the default, claims none and adds nothing. A non-finite reading counts as 0.

`assist.filter` weights the previous value, 0.97 at 500 Hz being 66 ms, and `assist.gain` is at most
0.5. In a simulation of one direction (8 kg, a hand, 15 ms of delay) the arm pressed on a stiff table
bounced with a faster filter or with 0.8, and stayed still up to 0.5 with this one. The introspection
channels `tau_assist_*` hold the torque. `assist.gain` and `assist.filter` are live.

## 7. crisp_controllers-joint-feedback.patch

Force feedback for a leader guided by hand: a torque in the direction of the follower's external
torque, `feedback.gain` times what of it exceeds `feedback.deadband` per joint, at most
`feedback.max_torque`. KUKA's external torque is what the environment does to the arm, so the hand is
pushed as the follower is. `feedback.topic` is a `sensor_msgs/JointState` with that torque in `effort`,
the joints matched by name when it names them; empty, the default, subscribes to none and adds nothing.
A message without a finite value for every joint is ignored.

After activation the first `feedback.tare` seconds of data add nothing and their mean is taken as zero;
the torque then rises over `feedback.ramp` seconds. Data older than `feedback.timeout` by the
controller's clock at receipt counts as zero, and when it comes back the torque rises again with the
same zero. `feedback.filter` weights the previous value, per cycle. The introspection channels
`tau_feedback_*` hold the torque. `feedback.gain`, 0 to 1, and `feedback.filter` are live.

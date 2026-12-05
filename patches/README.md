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

`crisp_controllers` is cloned at `0279dc8` and these four diffs go on it in the order below. Each
one applies on the one before it.

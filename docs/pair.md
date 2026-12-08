# A pair of arms

Bilateral teleoperation of two iiwa14s from one PC, joint to joint. A hand guides the leader, the follower
takes the leader's joint positions, and the leader gets a share of the follower's external joint torque.

| | Leader | Follower |
| --- | --- | --- |
| Namespace | `/leader` | `/follower` |
| Task | `hardware-leader` | `hardware-follower` |
| Driver's FRI port | 30200 | 30201 |
| In teleop | free drive, with the follower's torque added | `joint_follow_controller` |

The leader's joint `i` gets `feedback.gain` × the follower's external torque, filtered, beyond 1 Nm (A1-A4) or
0.3 Nm (A5-A7) and at most 20/20/15/15/6/5/4 Nm. The mean over the first 0.5 s of free drive is its zero, so the
follower must touch nothing when teleop starts; it then rises over 2 s. `config/pair_leader.yaml` sets the gain.

`joint_follow_controller` is a joint impedance on the leader's joints, 600/600/400/400/150/100/60 Nm/rad, at most
40/40/40/40/15/10/8 Nm. It goes to the leader's joints at 10 deg/s and then mirrors them. When the leader's joint
states stop, the follower holds where it is, and goes to the leader at 10 deg/s when they are back.

## The two cabinets

Both cabinets run the same `FRITorqueOnly`, client `172.31.1.148` port 30200, each with the load of its own tool on
`FTSensor` ([`sunrise_setup.md`](sunrise_setup.md)). The PC tells them apart by address: what the follower's cabinet
sends to 30200 goes to the follower's driver on 30201. Once after every boot of the PC, **before either
application starts**:

```bash
sudo iptables -t nat -A PREROUTING -s 172.31.1.157 -p udp --dport 30200 \
    -j DNAT --to-destination 172.31.1.148:30201
sudo iptables -t nat -L PREROUTING -n     # shows the rule
```

Without the rule both cabinets reach the leader's driver. Never start the follower's application without it.

## Start

1. The rule above.
2. `FRITorqueOnly` on the leader's smartPAD, then `pixi run -e jazzy hardware-leader`.
3. `FRITorqueOnly` on the follower's smartPAD, then `pixi run -e jazzy hardware-follower`.
4. `scripts/pair.py`:

| Command | What it does | Moves an arm? |
| --- | --- | --- |
| `python scripts/pair.py` | The joints and the state of both arms, and how far apart they are. | no |
| `python scripts/pair.py --start` | The leader is held, the follower goes to its joints, the leader is let go. | **the follower** |
| `python scripts/pair.py --home --start` | As `--start`, and the leader goes home with the follower mirroring it before it is let go. | **both** |
| `python scripts/pair.py --stop` | Both arms to REST, held where they stand. | no |

Each runs as `pixi run -e jazzy python scripts/pair.py`. Ctrl-C while arms move stops both at REST.

## Tune, live

```bash
pixi run -e jazzy ros2 param set /leader/cartesian_impedance_controller feedback.gain 0.3
pixi run -e jazzy ros2 param set /follower/joint_follow_controller stiffness "[400.0, 400.0, 300.0, 300.0, 100.0, 70.0, 40.0]"
pixi run -e jazzy ros2 param set /follower/joint_follow_controller damping "[50.0, 50.0, 35.0, 35.0, 12.0, 8.0, 5.0]"
```

## On the bench

`bench/sim_cabinet.py` is a simulated cabinet and arm for the real driver. Two of them, on ports 30200 and 30201
of the loopback, and the two hardware tasks run the whole pair without a robot.

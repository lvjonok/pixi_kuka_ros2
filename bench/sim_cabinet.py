# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "pin>=3", "protobuf>=5"]
# ///
"""A simulated Sunrise cabinet with an iiwa14: FRI 1.17 over UDP to a driver on 127.0.0.1.

The URDF, once, in the repo after `pixi run -e jazzy build`:

    pixi run -e jazzy bash -c 'xacro $(ros2 pkg prefix --share lbr_ros2_control)/system_integration/iiwa14/iiwa14.xacro robot_name:=lbr mode:=mock -o /tmp/iiwa14.urdf'

Then one cabinet and one driver per arm, in any order (the driver's remote_host stays INADDR_ANY):

    uv run bench/sim_cabinet.py --urdf /tmp/iiwa14.urdf --port 30200
    ROS_DOMAIN_ID=77 CYCLONEDDS_URI=file://$PWD/config/cyclonedds_loopback.xml \\
        pixi run -e jazzy ros2 launch pixi_kuka_ros2 crisp_hardware.launch.py

As FRITorqueOnly.java: gravity compensated, joint stiffness and damping 0, the client's torque added.
Outside COMMANDING_ACTIVE the brakes hold the arm. 100 ms without a command ends the session, and
the next one starts when a driver answers.

--hand FILE.csv is a hand on the flange: rows of t, x, y, z, in s and in m in the base axes from
where the flange is when the hand starts, at SIGUSR1 (`kill -USR1` the printed pid).
Ctrl-C or SIGTERM ends the cabinet and writes --log FILE.npz, one row per 2 ms cycle:

    t           time.time()
    q, dq       rad, rad/s
    tau_cmd     the client's torque, Nm
    tau_ext     the environment's torque on the arm, Nm, before the sensor's filter, noise and bias
    flange      lbr_link_ee's position in the base, m
    wall_force  N, upwards
    hand_force  x, y, z, N
"""

import argparse
import gc
import os
import signal
import socket
import time

import numpy as np
import pinocchio as pin
from google.protobuf import descriptor_pb2, descriptor_pool, message_factory

PERIOD = 0.002
SUBSTEPS = 4
DT = PERIOD / SUBSTEPS

ARMATURE = np.array([1.0, 1.0, 0.6, 0.5, 0.35, 0.13, 0.11])  # kg m2
COULOMB = np.array([0.3, 0.3, 0.3, 0.1, 0.1, 0.1, 0.1])  # Nm
COULOMB_SPEED = 0.002  # rad/s, where the friction is at 3/4 of COULOMB
VISCOUS = 0.1  # Nm s/rad
LIMIT_K, LIMIT_D = 2000.0, 20.0  # Nm/rad, Nm s/rad
ACTUATOR_TAU = 0.002
SENSOR_TAU = 0.005
SENSOR_NOISE = 0.05  # Nm
WALL_D = 100.0  # N s/m
HAND_ROT_K, HAND_ROT_D = 15.0, 1.0  # Nm/rad, Nm s/rad

STATES = ["IDLE", "MONITORING_WAIT", "MONITORING_READY", "COMMANDING_WAIT", "COMMANDING_ACTIVE"]
IDLE, MONITORING_WAIT, MONITORING_READY, COMMANDING_WAIT, COMMANDING_ACTIVE = range(5)
STATE_CYCLES = 250  # in each state on the way to COMMANDING_ACTIVE
LOST_CYCLES = 50  # without a command: 100 ms

# FRIMessages.proto of the FRI SDK 1.17, what is used of it. Enums are varints, as int32.
MESSAGES = {
    "JointValues": "repeated double value 1",
    "TimeStamp": "required uint32 sec 1, required uint32 nanosec 2",
    "Header": "required uint32 messageIdentifier 1, required uint32 sequenceCounter 2,"
    "required uint32 reflectedSequenceCounter 3",
    "ConnectionInfo": "required int32 sessionState 1, required int32 quality 2,"
    "optional uint32 sendPeriod 3, optional uint32 receiveMultiplier 4",
    "RobotInfo": "optional int32 numberOfJoints 1, optional int32 safetyState 2,"
    "repeated int32 driveState 5, optional int32 operationMode 6, optional int32 controlMode 7",
    "MonitorData": "optional JointValues measuredJointPosition 1,"
    "optional JointValues measuredTorque 2, optional JointValues commandedJointPosition 3,"
    "optional JointValues commandedTorque 4, optional JointValues externalTorque 5,"
    "optional TimeStamp timestamp 15",
    "IpoData": "optional JointValues jointPosition 1, optional int32 clientCommandMode 10,"
    "optional int32 overlayType 11, optional double trackingPerformance 12",
    "CommandData": "optional JointValues jointPosition 1, optional JointValues jointTorque 3",
    "Monitoring": "required Header header 1, optional RobotInfo robotInfo 2,"
    "optional MonitorData monitorData 3, optional ConnectionInfo connectionInfo 4,"
    "optional IpoData ipoData 5",
    "Command": "required Header header 1, optional CommandData commandData 2",
}
MONITORING_ID = 0x245142
EXCELLENT, AUTOMATIC, DRIVE_ACTIVE, JOINT_IMPEDANCE, TORQUE, JOINT_OVERLAY = 3, 2, 2, 2, 3, 1


def fri_messages() -> tuple[type, type]:
    """The classes of the monitoring and the command message."""
    field = descriptor_pb2.FieldDescriptorProto
    file = descriptor_pb2.FileDescriptorProto(name="fri.proto", package="fri", syntax="proto2")
    for name, spec in MESSAGES.items():
        message = file.message_type.add(name=name)
        for text in spec.split(","):
            label, kind, field_name, number = text.split()
            added = message.field.add(
                name=field_name, number=int(number), label=getattr(field, f"LABEL_{label.upper()}")
            )
            if kind in MESSAGES:
                added.type, added.type_name = field.TYPE_MESSAGE, f".fri.{kind}"
            else:
                added.type = getattr(field, f"TYPE_{kind.upper()}")
    pool = descriptor_pool.DescriptorPool()
    pool.Add(file)
    monitoring, command = (
        message_factory.GetMessageClass(pool.FindMessageTypeByName(f"fri.{name}"))
        for name in ("Monitoring", "Command")
    )
    return monitoring, command


class Arm:
    def __init__(self, args: argparse.Namespace):
        self.model = pin.buildModelFromUrdf(args.urdf)
        self.model.armature = ARMATURE
        self.data = self.model.createData()
        self.flange = self.model.getFrameId("lbr_link_ee")
        self.wall = args.wall
        self.hand_k, self.hand_d = args.hand_k, args.hand_d
        self.hand_rows = None
        if args.hand:
            rows = np.genfromtxt(args.hand, delimiter=",")
            self.hand_rows = rows[~np.isnan(rows).any(axis=1)]
        self.hand_time = None
        self.bias = np.array(args.bias)
        self.rng = np.random.default_rng(args.port)

        self.q = np.deg2rad(args.q)
        self.dq = np.zeros(7)
        self.tau = np.zeros(7)
        self.tau_ext = np.zeros(7)
        self.tau_ext_filtered = np.zeros(7)
        self.measured_torque = np.zeros(7)
        self.wall_force = 0.0
        self.hand_force = np.zeros(3)

    def start_hand(self) -> None:
        pin.framesForwardKinematics(self.model, self.data, self.q)
        self.hand_start = pin.SE3(self.data.oMf[self.flange])
        self.hand_time = 0.0

    def hand_point(self, t: float) -> np.ndarray:
        rows = self.hand_rows
        offset = [np.interp(t, rows[:, 0], rows[:, i]) for i in (1, 2, 3)]
        return self.hand_start.translation + offset

    def step(self, tau_cmd: np.ndarray, free: bool) -> None:
        """One FRI cycle."""
        hand = self.hand_rows is not None and self.hand_time is not None
        if hand:
            point = self.hand_point(self.hand_time)
            point_speed = (self.hand_point(self.hand_time + PERIOD) - point) / PERIOD
            self.hand_time += PERIOD
        for i in range(SUBSTEPS):
            pin.computeJointJacobians(self.model, self.data, self.q)
            pose = pin.updateFramePlacement(self.model, self.data, self.flange)
            jacobian = pin.getFrameJacobian(
                self.model, self.data, self.flange, pin.LOCAL_WORLD_ALIGNED
            )
            twist = jacobian @ self.dq
            wrench = np.zeros(6)
            if self.wall:
                height, stiffness = self.wall
                depth = height - pose.translation[2]
                push = stiffness * depth - WALL_D * twist[2]
                self.wall_force = max(0.0, push) if depth > 0.0 else 0.0
                wrench[2] += self.wall_force
            if hand:
                target = point + point_speed * (i * DT)
                turn = pin.log3(self.hand_start.rotation @ pose.rotation.T)
                self.hand_force = self.hand_k * (target - pose.translation) + self.hand_d * (
                    point_speed - twist[:3]
                )
                wrench[:3] += self.hand_force
                wrench[3:] += HAND_ROT_K * turn - HAND_ROT_D * twist[3:]
            self.tau_ext = jacobian.T @ wrench
            self.move(tau_cmd, free)
        self.tau_ext_filtered += (1.0 - np.exp(-PERIOD / SENSOR_TAU)) * (
            self.tau_ext - self.tau_ext_filtered
        )

    def move(self, tau_cmd: np.ndarray, free: bool) -> None:
        model, q, dq = self.model, self.q, self.dq
        gravity = pin.computeGeneralizedGravity(model, self.data, q)
        if not free:
            self.dq = np.zeros(7)
            self.tau = np.zeros(7)
            self.measured_torque = gravity
            return
        self.tau = self.tau + (1.0 - np.exp(-DT / ACTUATOR_TAU)) * (tau_cmd - self.tau)
        friction = COULOMB * np.tanh(dq / COULOMB_SPEED) + VISCOUS * dq
        over = np.clip(q, model.lowerPositionLimit, model.upperPositionLimit) - q
        limit = LIMIT_K * over - LIMIT_D * dq * (over != 0.0)
        self.measured_torque = gravity + self.tau - friction
        ddq = pin.aba(model, self.data, q, dq, self.measured_torque + limit + self.tau_ext)
        self.dq = dq + DT * ddq
        self.q = q + DT * self.dq

    def sensors(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """The joints, the measured torque and the external torque, as the cabinet reports them."""
        noise = SENSOR_NOISE * self.rng.standard_normal(7)
        return self.q, self.measured_torque, self.tau_ext_filtered + self.bias + noise

    def row(self, tau_cmd: np.ndarray) -> tuple:
        flange = self.data.oMf[self.flange].translation.copy()
        return (
            time.time(), self.q, self.dq, tau_cmd, self.tau_ext, flange, self.wall_force,
            self.hand_force,
        )  # fmt: skip


class Cabinet:
    def __init__(self, port: int, q: np.ndarray):
        self.port = port
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("127.0.0.1", 0))
        self.socket.setblocking(False)
        monitoring, self.command_class = fri_messages()
        self.start_time = time.time_ns()
        self.cycle = 0
        self.reflected = 0
        self.state = MONITORING_WAIT
        self.state_cycles = 0
        self.silent = LOST_CYCLES
        self.tau_cmd = np.zeros(7)
        self.q_cmd = q
        self.q_ipo = q

        self.message = monitoring()
        self.message.header.messageIdentifier = MONITORING_ID
        robot = self.message.robotInfo
        robot.numberOfJoints = 7
        robot.safetyState = 0
        robot.driveState.extend([DRIVE_ACTIVE] * 7)
        robot.operationMode = AUTOMATIC
        robot.controlMode = JOINT_IMPEDANCE
        connection = self.message.connectionInfo
        connection.quality = EXCELLENT
        connection.sendPeriod = int(PERIOD * 1000)
        connection.receiveMultiplier = 1

    def enter(self, state: int, why: str = "") -> None:
        print(f"[{self.port}] {STATES[self.state]} -> {STATES[state]}{why}", flush=True)
        self.state = state
        self.state_cycles = 0

    def receive(self, q: np.ndarray) -> None:
        """Take the latest command, and move on in the session."""
        packet = None
        try:
            while True:
                packet = self.socket.recv(1500)
        except BlockingIOError:
            pass
        self.silent += 1
        self.state_cycles += 1
        if packet:
            self.silent = 0
            command = self.command_class.FromString(packet)
            self.reflected = command.header.sequenceCounter
            if command.commandData.HasField("jointPosition"):
                self.q_cmd = np.array(command.commandData.jointPosition.value)
            if command.commandData.HasField("jointTorque"):
                self.tau_cmd = np.array(command.commandData.jointTorque.value)

        if self.silent >= LOST_CYCLES:
            self.state_cycles = 0
            if self.state != MONITORING_WAIT:
                self.enter(MONITORING_WAIT, ": no command for 100 ms")
                self.tau_cmd = np.zeros(7)
        elif packet and self.state < COMMANDING_ACTIVE and self.state_cycles > STATE_CYCLES:
            self.enter(self.state + 1)
            self.q_ipo = q

    def send(self, q: np.ndarray, measured: np.ndarray, external: np.ndarray) -> None:
        message = self.message
        message.header.sequenceCounter = self.cycle
        message.header.reflectedSequenceCounter = self.reflected
        message.connectionInfo.sessionState = self.state
        data = message.monitorData
        data.measuredJointPosition.value[:] = q.tolist()
        data.measuredTorque.value[:] = measured.tolist()
        data.commandedJointPosition.value[:] = self.q_cmd.tolist()
        data.commandedTorque.value[:] = self.tau_cmd.tolist()
        data.externalTorque.value[:] = external.tolist()
        now = self.start_time + self.cycle * round(PERIOD * 1e9)
        data.timestamp.sec, data.timestamp.nanosec = divmod(now, 10**9)
        if self.state >= COMMANDING_WAIT:
            message.ipoData.jointPosition.value[:] = self.q_ipo.tolist()
            message.ipoData.clientCommandMode = TORQUE
            message.ipoData.overlayType = JOINT_OVERLAY
            message.ipoData.trackingPerformance = 1.0
        else:
            message.ClearField("ipoData")
        self.socket.sendto(message.SerializeToString(), ("127.0.0.1", self.port))
        self.cycle += 1


def run(args: argparse.Namespace) -> None:
    arm = Arm(args)
    cabinet = Cabinet(args.port, arm.q)
    log = []
    signals = set()
    for number in (signal.SIGINT, signal.SIGTERM, signal.SIGUSR1):
        signal.signal(number, lambda number, _: signals.add(number))
    print(f"[{args.port}] pid {os.getpid()}, {STATES[cabinet.state]}", flush=True)

    # A collection over the growing log would take longer than a cycle.
    gc.disable()
    deadline = report = time.perf_counter()
    cycles, work, worst = 0, 0.0, 0.0
    while not signals & {signal.SIGINT, signal.SIGTERM}:
        if signal.SIGUSR1 in signals:
            signals.remove(signal.SIGUSR1)
            arm.start_hand()
            print(f"[{args.port}] hand on at {time.time():.3f}", flush=True)
        woke = time.perf_counter()
        # The step first: a command is in the arm one cycle after it came.
        arm.step(cabinet.tau_cmd, cabinet.state == COMMANDING_ACTIVE)
        cabinet.receive(arm.q)
        cabinet.send(*arm.sensors())
        if args.log:
            log.append(arm.row(cabinet.tau_cmd))
        now = time.perf_counter()
        cycles, work, worst = cycles + 1, work + now - woke, max(worst, woke - deadline)
        if now - report >= 5.0:
            print(
                f"[{args.port}] {cycles / (now - report):.1f} Hz, {1e6 * work / cycles:.0f} us a "
                f"cycle, latest {1e3 * worst:.1f} ms late",
                flush=True,
            )
            report, cycles, work, worst = now, 0, 0.0, 0.0
        deadline += PERIOD
        if now < deadline:
            time.sleep(deadline - now)
        elif now > deadline + PERIOD:
            deadline = now

    cabinet.enter(IDLE)
    cabinet.send(*arm.sensors())
    if args.log:
        names = ["t", "q", "dq", "tau_cmd", "tau_ext", "flange", "wall_force", "hand_force"]
        with open(args.log, "wb") as file:
            np.savez(file, **{name: np.array(c) for name, c in zip(names, zip(*log))})
        print(f"[{args.port}] {len(log)} cycles in {args.log}")


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--urdf", required=True)
    parser.add_argument("--port", type=int, default=30200, help="the driver's port_id")
    parser.add_argument(
        "--q", type=float, nargs=7, default=[0, 30, 0, -75, 0, 75, 0], help="start joints, deg"
    )
    parser.add_argument(
        "--wall", type=float, nargs=2, metavar=("Z", "K"),
        help="a floor for the flange at height Z m, of K N/m",
    )  # fmt: skip
    parser.add_argument("--hand", metavar="FILE.csv")
    parser.add_argument("--hand-k", type=float, default=300.0, help="N/m")
    parser.add_argument("--hand-d", type=float, default=20.0, help="N s/m")
    parser.add_argument(
        "--bias", type=float, nargs=7, default=[0] * 7,
        help="Nm on the reported external torque, as a load error (the driver refuses above 2)",
    )  # fmt: skip
    parser.add_argument("--log", metavar="FILE.npz")
    run(parser.parse_args())


if __name__ == "__main__":
    main()

// An FRI torque-overlay app with Sunrise's joint spring at zero: client 172.31.1.148 on port 30200,
// send period 2 ms, joint impedance 0 Nm/rad on every joint, the FTSensor tool on the flange. Sunrise
// compensates gravity of the arm and of the declared tool load and adds the client's torque; nothing
// else holds the arm, at REST too. The position the client sends carries no torque and only keeps
// KUKA's friction compensation engaged. Damping scales with the stiffness, so 0.7 here adds none.
package lbr_fri_ros2;

import java.util.concurrent.TimeUnit;
import java.util.concurrent.TimeoutException;

import com.kuka.connectivity.fastRobotInterface.ClientCommandMode;
import com.kuka.connectivity.fastRobotInterface.FRIConfiguration;
import com.kuka.connectivity.fastRobotInterface.FRIJointOverlay;
import com.kuka.connectivity.fastRobotInterface.FRISession;
import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import com.kuka.roboticsAPI.controllerModel.Controller;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.executionModel.CommandInvalidException;
import com.kuka.roboticsAPI.geometricModel.Tool;
import com.kuka.roboticsAPI.motionModel.PositionHold;
import com.kuka.roboticsAPI.motionModel.controlModeModel.JointImpedanceControlMode;

import tools.FTSensor;

public class FRITorqueOnly extends RoboticsAPIApplication {
    private Controller _lbrController;
    private LBR _lbr;
    private Tool _ftSensor;
    private String _clientName;
    private int _clientPort;

    @Override
    public void initialize() {
        _lbrController = (Controller) getContext().getControllers().toArray()[0];
        _lbr = (LBR) _lbrController.getDevices().toArray()[0];
        _ftSensor = getApplicationData().createFromTemplate(FTSensor.NAME);
        _ftSensor.attachTo(_lbr.getFlange());
        if (_ftSensor.getLoadData().getMass() == 0.0) {
            getLogger().warn("Tool '" + FTSensor.NAME + "' has no load data yet - the arm drifts with zero stiffness");
        }
        _clientName = "172.31.1.148";
        _clientPort = 30200;
    }

    private void doFRISession(FRIConfiguration friConfiguration) {
        getLogger().info("Creating FRI connection to " + friConfiguration.getHostName() +
                ":" + friConfiguration.getPortOnRemote());
        getLogger().info("SendPeriod: " + friConfiguration.getSendPeriodMilliSec() + "ms |"
                + " ReceiveMultiplier: " + friConfiguration.getReceiveMultiplier());

        FRISession friSession = new FRISession(friConfiguration);
        try {
            friSession.await(3600, TimeUnit.SECONDS);
        } catch (final TimeoutException e) {
            getLogger().error(e.getLocalizedMessage());
            friSession.close();
            return;
        }

        getLogger().info("FRI connection established. Joint stiffness 0: only the client's torque holds the arm.");
        FRIJointOverlay jointOverlay = new FRIJointOverlay(
            friSession, ClientCommandMode.TORQUE);

        JointImpedanceControlMode ctrMode =
            new JointImpedanceControlMode(0, 0, 0, 0, 0, 0, 0);
        ctrMode.setDampingForAllJoints(0.7);
        PositionHold posHold = new PositionHold(ctrMode, -1, TimeUnit.SECONDS);

        try {
            _lbr.move(posHold.addMotionOverlay(jointOverlay));
        } catch (final CommandInvalidException e) {
            getLogger().error(e.getLocalizedMessage());
        } finally {
            friSession.close();
        }
    }

    @Override
    public void run() {
        FRIConfiguration friConfiguration = FRIConfiguration.createRemoteConfiguration(_lbr, _clientName);
        friConfiguration.setSendPeriodMilliSec(2);
        friConfiguration.setPortOnRemote(_clientPort);
        while (true) {
            doFRISession(friConfiguration);
        }
    }

    public static void main(final String[] args) {
        final FRITorqueOnly app = new FRITorqueOnly();
        app.runApplication();
    }
}

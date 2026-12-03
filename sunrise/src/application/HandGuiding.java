package application;

import javax.inject.Inject;

import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import com.kuka.roboticsAPI.deviceModel.JointPosition;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.deviceModel.OperationMode;
import com.kuka.roboticsAPI.geometricModel.Frame;
import com.kuka.roboticsAPI.geometricModel.Tool;
import com.kuka.roboticsAPI.motionModel.IMotionContainer;
import com.kuka.roboticsAPI.motionModel.PositionHold;
import com.kuka.roboticsAPI.motionModel.controlModeModel.JointImpedanceControlMode;
import com.kuka.roboticsAPI.uiModel.ApplicationDialogType;

import tools.FTSensor;

/**
 * Free-drive hand guiding without a hand guiding enabling device.
 * The robot holds its position in joint impedance control with zero stiffness
 * (gravity compensated), so it can be pushed by hand. Runs in T1 only, where
 * motion requires holding the enabling switch on the smartPAD.
 */
public class HandGuiding extends RoboticsAPIApplication {

	private static final double stiffness = 0;	// Nm/rad, 0 = free floating
	private static final double damping = 0.7;	// 0.1 .. 1.0

	@Inject
	private LBR lbr;

	private Tool ftSensor;

	private final static String informationText=
			"Free-drive hand guiding (T1 only)." + "\n" +
			"\n" +
			"Hold the enabling switch on the smartPAD and push the robot by hand. " +
			"Releasing the enabling switch stops the robot." + "\n" +
			"Check that the tool load data is correct, otherwise the robot drifts.";

	public void initialize() {
		// The tool is attached so its load is compensated while guiding.
		// It is defined in RoboticsAPI.data.xml, so load data determination
		// on the smartPAD writes into the same definition.
		ftSensor = getApplicationData().createFromTemplate(FTSensor.NAME);
		ftSensor.attachTo(lbr.getFlange());
		if (ftSensor.getLoadData().getMass() == 0.0)
		{
			getLogger().warn("Tool '" + FTSensor.NAME + "' has no load data yet - the robot may drift during free drive");
		}
	}

	public void run() {
		if (OperationMode.T1 != lbr.getOperationMode())
		{
			getLogger().error("Free-drive hand guiding is only allowed in T1 - current mode: " + lbr.getOperationMode());
			getApplicationUI().displayModalDialog(ApplicationDialogType.ERROR,
					"Switch the controller to T1 to use free-drive hand guiding.", "OK");
			return;
		}

		getLogger().info("Show modal dialog and wait for user to confirm");
		int isCancel = getApplicationUI().displayModalDialog(ApplicationDialogType.QUESTION, informationText, "OK", "Cancel");
		if (isCancel == 1)
		{
			return;
		}

		JointImpedanceControlMode freeDrive = new JointImpedanceControlMode(
				stiffness, stiffness, stiffness, stiffness, stiffness, stiffness, stiffness);
		freeDrive.setDampingForAllJoints(damping);

		getLogger().info("Free drive active - hold the smartPAD enabling switch and guide the robot");
		IMotionContainer freeDriveContainer = lbr.moveAsync(new PositionHold(freeDrive, -1, null));

		getApplicationUI().displayModalDialog(ApplicationDialogType.INFORMATION, "Press OK to finish free drive.", "OK");

		// As soon as the modal dialog returns, the motion container will be cancelled and the robot holds its position.
		freeDriveContainer.cancel();

		logCurrentPosition();
		getLogger().info("Hand guiding application finished");
	}

	private void logCurrentPosition() {
		JointPosition joints = lbr.getCurrentJointPosition();
		StringBuilder sb = new StringBuilder("Joint position [deg]:");
		for (int i = 0; i < joints.getAxisCount(); i++) {
			sb.append(String.format(" A%d=%.1f", i + 1, Math.toDegrees(joints.get(i))));
		}
		getLogger().info(sb.toString());

		Frame tcp = lbr.getCurrentCartesianPosition(ftSensor.getFrame(FTSensor.TCP_FRAME));
		getLogger().info(String.format("TCP position [mm]: X=%.1f Y=%.1f Z=%.1f",
				tcp.getX(), tcp.getY(), tcp.getZ()));
	}
}

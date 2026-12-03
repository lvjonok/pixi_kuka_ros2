package lbr_fri_ros2;

import static com.kuka.roboticsAPI.motionModel.BasicMotions.positionHold;

import java.util.concurrent.TimeUnit;
import java.util.concurrent.TimeoutException;

import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import com.kuka.roboticsAPI.controllerModel.Controller;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.geometricModel.Tool;
import com.kuka.roboticsAPI.uiModel.ApplicationDialogType;
import com.kuka.roboticsAPI.motionModel.controlModeModel.*;
import com.kuka.connectivity.fastRobotInterface.*;

import tools.FTSensor;

public class LBRServer extends RoboticsAPIApplication {
	// members
	private LBR lbr_;
	private Controller lbr_controller_;
	private Tool ft_sensor_;

	// FRI parameters: joint impedance control with joint torque commands from the ROS2 client
	private static final String CLIENT_NAME = "172.31.1.148";  // remote PC running lbr_fri_ros2
	private static final ClientCommandMode COMMAND_MODE = ClientCommandMode.TORQUE;
	private static final double STIFFNESS = 200;	// Nm/rad, per joint
	private static final double DAMPING = 0.3;		// 0 .. 1, KUKA default is 0.7
	private int send_period_;
	private String[] send_periods_ = {"1", "2", "5", "10"};  // send period in ms

	private FRIConfiguration fri_configuration_;
	private FRISession fri_session_;
	private FRIJointOverlay fri_overlay_;

	private AbstractMotionControlMode control_mode_;

	// methods
	public void request_user_config() {
		// send period
		int id = getApplicationUI().displayModalDialog(
				ApplicationDialogType.QUESTION,
				"Select the desired FRI send period [ms]:",
				send_periods_
		);
		send_period_ = Integer.valueOf(send_periods_[id]);
		getLogger().info("Send period set to: " + send_period_);
	}

	public void configure_fri() {
		fri_configuration_ = FRIConfiguration.createRemoteConfiguration(lbr_, CLIENT_NAME);
		fri_configuration_.setSendPeriodMilliSec(send_period_);

        getLogger().info("Creating FRI connection to " + fri_configuration_.getHostName());
        getLogger().info(
			"SendPeriod: " + fri_configuration_.getSendPeriodMilliSec() + "ms |"
	        + " ReceiveMultiplier: " + fri_configuration_.getReceiveMultiplier()
        );

        fri_session_ = new FRISession(fri_configuration_);
        fri_overlay_ = new FRIJointOverlay(fri_session_, COMMAND_MODE);

        fri_session_.addFRISessionListener(new IFRISessionListener() {
	    	@Override
	    	public void onFRISessionStateChanged(FRIChannelInformation friChannelInformation) {
	    		getLogger().info("Session State change " + friChannelInformation.getFRISessionState().toString() );
	    	}

	    	@Override
	    	public void onFRIConnectionQualityChanged(FRIChannelInformation friChannelInformation) {
		    	getLogger().info("Quality change signalled "+friChannelInformation.getQuality());
		    	getLogger().info("Jitter "+friChannelInformation.getJitter());
		    	getLogger().info("Latency "+friChannelInformation.getLatency());
	    	}
    	});

        // try to connect
        try {
        	fri_session_.await(10, TimeUnit.SECONDS);
        } catch (final TimeoutException e) {
        	getLogger().error(e.getLocalizedMessage());
        	return;
        }

        getLogger().info("FRI connection established.");
	}

	@Override
	public void initialize() {
        lbr_controller_ = (Controller) getContext().getControllers().toArray()[0];
        lbr_ = (LBR) lbr_controller_.getDevices().toArray()[0];

        // attach the tool to the flange so its load is compensated during FRI
        ft_sensor_ = getApplicationData().createFromTemplate(FTSensor.NAME);
        ft_sensor_.attachTo(lbr_.getFlange());
        if (ft_sensor_.getLoadData().getMass() == 0.0)
        {
        	getLogger().warn("Tool '" + FTSensor.NAME + "' has no load data yet - measured torques will include the tool load");
        }

        // torque command mode requires joint impedance control
        JointImpedanceControlMode joint_impedance_ = new JointImpedanceControlMode(lbr_.getJointCount());
        joint_impedance_.setStiffnessForAllJoints(STIFFNESS);
        joint_impedance_.setDampingForAllJoints(DAMPING);
        control_mode_ = joint_impedance_;
        getLogger().info("Remote address: " + CLIENT_NAME + " | Control mode: JOINT_IMPEDANCE_CONTROL | Command mode: " + COMMAND_MODE.name());
        getLogger().info("Stiffness: " + STIFFNESS + " Nm/rad | Damping: " + DAMPING);

        // set FRI parameters
		request_user_config();

		// configure the FRI
		configure_fri();
	}

	@Override
	public void run() {
		// run the FRI
		lbr_.move(positionHold(control_mode_, -1, TimeUnit.SECONDS).addMotionOverlay(fri_overlay_));
		return;
	}

	@Override
	public void dispose() {
		// close connection
		getLogger().info("Disposing FRI session.");
		fri_session_.close();

		super.dispose();
	}

	/**
	 * main
	 *
	 * @param args
	 */
	public static void main(final String[] args) {
		LBRServer app = new LBRServer();
		app.runApplication();
	}
}

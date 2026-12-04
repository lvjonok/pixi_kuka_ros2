package tools;

/**
 * Names of the force/torque sensor tool as defined in RoboticsAPI.data.xml.
 * <p>
 * Load the tool in an application with
 * <code>getApplicationData().createFromTemplate(FTSensor.NAME)</code>.
 * Mass, center of mass and the TCP frame are maintained in the project data
 * (object templates), not here, so a load data determination on the smartPAD
 * updates the same definition.
 */
public class FTSensor {

	public static final String NAME = "FTSensor";
	public static final String TCP_FRAME = "TCP";

	private FTSensor() {
	}
}

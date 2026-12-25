package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.Drivetrain;

/** Drives with the Xbox controller: the left stick moves, the right stick rotates. */
public class DriveWithJoysticks extends Command {

	private final Drivetrain m_drivetrain;
	private final CommandXboxController m_controller;

	/**
	 * Creates the driving command.
	 *
	 * @param drivetrain the drivetrain to control
	 * @param controller the driver's controller
	 */
	public DriveWithJoysticks(Drivetrain drivetrain, CommandXboxController controller) {
		m_drivetrain = drivetrain;
		m_controller = controller;
		addRequirements(drivetrain);
	}

	/** Reads the joysticks and drives. Runs about 50 times per second. */
	@Override
	public void execute() {
		// Up and left are negative on the controller, but positive for the robot
		double forward = -applyDeadband(m_controller.getLeftY());
		double left = -applyDeadband(m_controller.getLeftX());
		double rotation = -applyDeadband(m_controller.getRightX());

		m_drivetrain.drive(
				forward * Constants.kMaxSpeedMetersPerSecond * Constants.kDriverSpeedLimit,
				left * Constants.kMaxSpeedMetersPerSecond * Constants.kDriverSpeedLimit,
				rotation * Constants.kMaxRotationRadiansPerSecond * Constants.kDriverSpeedLimit);
	}

	/** Stops the robot when the command ends. */
	@Override
	public void end(boolean interrupted) {
		m_drivetrain.stop();
	}

	/** Ignores small joystick movements, so the robot doesn't creep. */
	private double applyDeadband(double value) {
		return MathUtil.applyDeadband(value, OperatorConstants.kJoystickDeadband);
	}
}

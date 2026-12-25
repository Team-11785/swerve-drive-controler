package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.Drivetrain;

/**
 * Drives with the Xbox controller. The left stick moves the robot. The robot turns to face the
 * direction the right stick points, and keeps facing it after the stick is released.
 */
public class DriveWithJoysticks extends Command {

	/** Fastest turning speed the driver can use, in radians per second. */
	private static final double kMaxTurnSpeed =
			Constants.kMaxRotationRadiansPerSecond * Constants.kDriverSpeedLimit;

	private final Drivetrain m_drivetrain;
	private final CommandXboxController m_controller;

	/** Calculates how fast to turn, from how far the robot is from the target direction. */
	private final PIDController m_headingController = new PIDController(Constants.kPHeading, 0, 0);

	/** The direction the robot should face. 0 is forward, 90 degrees is left. */
	private Rotation2d m_targetHeading = Rotation2d.kZero;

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

		// Turn the short way around
		m_headingController.enableContinuousInput(-Math.PI, Math.PI);
		m_headingController.setTolerance(Math.toRadians(Constants.kHeadingToleranceDegrees));
	}

	/** Keeps the current direction, so the robot doesn't turn by itself when it is enabled. */
	@Override
	public void initialize() {
		m_headingController.reset();
		m_targetHeading = m_drivetrain.getHeading();
	}

	/** Reads the joysticks and drives. Runs about 50 times per second. */
	@Override
	public void execute() {
		// Up and left are negative on the controller, but positive for the robot
		double forward = -applyDeadband(m_controller.getLeftY());
		double left = -applyDeadband(m_controller.getLeftX());

		updateTargetHeading();

		m_drivetrain.drive(
				forward * Constants.kMaxSpeedMetersPerSecond * Constants.kDriverSpeedLimit,
				left * Constants.kMaxSpeedMetersPerSecond * Constants.kDriverSpeedLimit,
				calculateTurnSpeed());
	}

	/** Stops the robot when the command ends. */
	@Override
	public void end(boolean interrupted) {
		m_drivetrain.stop();
	}

	/** Changes the target direction when the right stick is pushed far enough to be clear. */
	private void updateTargetHeading() {
		double stickForward = -m_controller.getRightY();
		double stickLeft = -m_controller.getRightX();

		if (Math.hypot(stickForward, stickLeft) > OperatorConstants.kHeadingStickThreshold) {
			m_targetHeading = new Rotation2d(stickForward, stickLeft);
		}
	}

	/** Gets the turning speed toward the target direction, in radians per second. */
	private double calculateTurnSpeed() {
		double turnSpeed = m_headingController.calculate(
				m_drivetrain.getHeading().getRadians(), m_targetHeading.getRadians());

		// Close enough: stop turning, so the wheels don't shake
		if (m_headingController.atSetpoint()) {
			return 0.0;
		}

		return MathUtil.clamp(turnSpeed, -kMaxTurnSpeed, kMaxTurnSpeed);
	}

	/** Ignores small joystick movements, so the robot doesn't creep. */
	private double applyDeadband(double value) {
		return MathUtil.applyDeadband(value, OperatorConstants.kJoystickDeadband);
	}
}

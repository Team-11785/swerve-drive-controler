package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.Drivetrain;

/**
 * Drives with the Xbox controller.
 *
 * <p>Left stick: moves the robot on the field. Up is always away from the driver, no matter where
 * the robot is facing. Right stick: turns the robot. Left trigger: slow mode.
 */
public class DriveWithJoysticks extends Command {

	private static final double kLoopSeconds = 0.02;

	/** After turning, wait this many loops before holding the direction, so it doesn't jump back. */
	private static final int kLoopsBeforeHolding = 12;

	private final Drivetrain m_drivetrain;
	private final CommandXboxController m_controller;

	/** Calculates how fast to turn, from how far the robot is from the target direction. */
	private final PIDController m_headingController = new PIDController(Constants.kPHeading, 0, 0);

	/** The direction the robot should face. 0 is away from the driver, 90 degrees is left. */
	private Rotation2d m_targetHeading = Rotation2d.kZero;

	/** The speed we are asking for now, in meters per second on the field. */
	private Translation2d m_velocity = Translation2d.kZero;

	/** The turning speed we are asking for now, in radians per second. */
	private double m_turnSpeed = 0.0;

	private int m_loopsSinceTurning = kLoopsBeforeHolding;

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

	/** Starts from standing still and keeps the current direction, so the robot doesn't jump. */
	@Override
	public void initialize() {
		m_headingController.reset();
		m_targetHeading = m_drivetrain.getHeading();
		m_velocity = Translation2d.kZero;
		m_turnSpeed = 0.0;
		m_loopsSinceTurning = kLoopsBeforeHolding;
	}

	/** Reads the joysticks and drives. Runs about 50 times per second. */
	@Override
	public void execute() {
		double slowModeScale = getSlowModeScale();
		double maxTurnSpeed = Math.toRadians(Constants.kDriverTurnDegreesPerSecond) * slowModeScale;

		updateVelocity(Constants.kDriverSpeedLimit * slowModeScale);

		double turnSpeed = Constants.kRightStickPointsDirection
				? turnTowardStick(maxTurnSpeed)
				: turnWithStick(maxTurnSpeed);
		updateTurnSpeed(turnSpeed);

		m_drivetrain.driveFieldRelative(m_velocity.getX(), m_velocity.getY(), m_turnSpeed);
	}

	/** Stops the robot when the command ends. */
	@Override
	public void end(boolean interrupted) {
		m_drivetrain.stop();
	}

	// ---------- Moving ----------

	/** Gets 1.0 normally, or a smaller number in slow mode. */
	private double getSlowModeScale() {
		boolean slowMode = m_controller.getLeftTriggerAxis() > 0.5;
		return slowMode ? Constants.kSlowModeSpeed : 1.0;
	}

	/** Moves the speed toward what the left stick asks for, without accelerating too fast. */
	private void updateVelocity(double speedLimit) {
		// Up and left are negative on the controller, but positive on the field
		Translation2d stick = new Translation2d(-m_controller.getLeftY(), -m_controller.getLeftX());
		Translation2d target = shapeStick(stick).times(Constants.kMaxSpeedMetersPerSecond * speedLimit);

		Translation2d change = target.minus(m_velocity);
		double maxChange = Constants.kMaxAcceleration * kLoopSeconds;
		if (change.getNorm() > maxChange) {
			change = change.times(maxChange / change.getNorm());
		}

		m_velocity = m_velocity.plus(change);
	}

	/** Ignores tiny movements and gives finer control at low speed, in the same direction. */
	private static Translation2d shapeStick(Translation2d stick) {
		double push = Math.min(stick.getNorm(), 1.0);
		double shaped = shape(push);
		return shaped == 0.0 ? Translation2d.kZero : stick.times(shaped / stick.getNorm());
	}

	/** Deadband, then squaring: half a push gives about a quarter of the speed. */
	private static double shape(double value) {
		double afterDeadband = MathUtil.applyDeadband(value, OperatorConstants.kJoystickDeadband);
		return Math.copySign(afterDeadband * afterDeadband, afterDeadband);
	}

	// ---------- Turning ----------

	/** Starts turning gently. Slowing down and stopping are immediate, so the robot stays accurate. */
	private void updateTurnSpeed(double target) {
		boolean sameDirection = target * m_turnSpeed > 0.0;
		double currentSpeed = sameDirection ? Math.abs(m_turnSpeed) : 0.0;
		double maxChange = Math.toRadians(Constants.kDriverTurnAcceleration) * kLoopSeconds;

		m_turnSpeed = Math.copySign(Math.min(Math.abs(target), currentSpeed + maxChange), target);
	}

	/** Turns to face the direction the right stick points. Stops turning when the stick is released. */
	private double turnTowardStick(double maxTurnSpeed) {
		double stickForward = -m_controller.getRightY();
		double stickLeft = -m_controller.getRightX();

		if (Math.hypot(stickForward, stickLeft) > OperatorConstants.kHeadingStickThreshold) {
			Rotation2d stickDirection = new Rotation2d(stickForward, stickLeft);

			// Ignore small thumb movements, so the robot doesn't twitch
			double change = Math.abs(stickDirection.minus(m_targetHeading).getDegrees());
			if (change > OperatorConstants.kHeadingStickWobbleDegrees) {
				m_targetHeading = stickDirection;
			}

			m_loopsSinceTurning = 0;
			return holdHeading(maxTurnSpeed);
		}

		// Released: stop first, then hold the direction where the robot stopped
		m_loopsSinceTurning++;
		if (m_loopsSinceTurning < kLoopsBeforeHolding) {
			m_targetHeading = m_drivetrain.getHeading();
			return 0.0;
		}

		return holdHeading(maxTurnSpeed);
	}

	/** Turns while the right stick is pushed sideways, and holds the direction after release. */
	private double turnWithStick(double maxTurnSpeed) {
		double turn = shape(-m_controller.getRightX());

		m_loopsSinceTurning = turn == 0.0 ? m_loopsSinceTurning + 1 : 0;
		if (m_loopsSinceTurning < kLoopsBeforeHolding) {
			m_targetHeading = m_drivetrain.getHeading();
			return turn * maxTurnSpeed;
		}

		return holdHeading(maxTurnSpeed);
	}

	/** Gets the turning speed toward the target direction, in radians per second. */
	private double holdHeading(double maxTurnSpeed) {
		double turnSpeed = m_headingController.calculate(
				m_drivetrain.getHeading().getRadians(), m_targetHeading.getRadians());

		// Close enough: stop turning, so the wheels don't shake
		if (m_headingController.atSetpoint()) {
			return 0.0;
		}

		return MathUtil.clamp(turnSpeed, -maxTurnSpeed, maxTurnSpeed);
	}
}

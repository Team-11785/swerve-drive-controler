package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.BackLeft;
import frc.robot.Constants.BackRight;
import frc.robot.Constants.FrontLeft;
import frc.robot.Constants.FrontRight;

/** The whole swerve drive: four modules that move together. */
public class Drivetrain extends SubsystemBase {

	private static final double kLoopSeconds = 0.02;

	/** Name of the switch on the dashboard. */
	private static final String kSafetySwitch = "Safety";

	// ---------- Modules ----------

	private final SwerveModule m_frontLeft = new SwerveModule(
			"Front left",
			FrontLeft.kDriveMotorId,
			FrontLeft.kTurningMotorId,
			FrontLeft.kEncoderId,
			Math.toRadians(FrontLeft.kEncoderOffsetDegrees),
			FrontLeft.kDriveDirection);

	private final SwerveModule m_frontRight = new SwerveModule(
			"Front right",
			FrontRight.kDriveMotorId,
			FrontRight.kTurningMotorId,
			FrontRight.kEncoderId,
			Math.toRadians(FrontRight.kEncoderOffsetDegrees),
			FrontRight.kDriveDirection);

	private final SwerveModule m_backLeft = new SwerveModule(
			"Back left",
			BackLeft.kDriveMotorId,
			BackLeft.kTurningMotorId,
			BackLeft.kEncoderId,
			Math.toRadians(BackLeft.kEncoderOffsetDegrees),
			BackLeft.kDriveDirection);

	private final SwerveModule m_backRight = new SwerveModule(
			"Back right",
			BackRight.kDriveMotorId,
			BackRight.kTurningMotorId, // TODO reassign all IDs
			BackRight.kEncoderId,
			Math.toRadians(BackRight.kEncoderOffsetDegrees),
			BackRight.kDriveDirection);

	// ---------- Kinematics ----------

	/** Wheel positions from the robot's center: +X is forward, +Y is left. */
	private final SwerveDriveKinematics m_kinematics = new SwerveDriveKinematics(
			new Translation2d(Constants.kFrontToBackMeters / 2, Constants.kLeftToRightMeters / 2),
			new Translation2d(Constants.kFrontToBackMeters / 2, -Constants.kLeftToRightMeters / 2),
			new Translation2d(-Constants.kFrontToBackMeters / 2, Constants.kLeftToRightMeters / 2),
			new Translation2d(-Constants.kFrontToBackMeters / 2, -Constants.kLeftToRightMeters / 2));

	// ---------- Position on the field ----------

	/** Shows the robot on a field map. */
	private final Field2d m_field = new Field2d();

	private final T265Gyro m_gyro = new T265Gyro();

	/** The camera's last direction. Null when the camera is not working. */
	private Rotation2d m_lastGyroYaw = null;

	/**
	 * Estimated from the wheels, so it slowly becomes less accurate when they slip.
	 */
	private Pose2d m_estimatedPose = new Pose2d(3.0, 4.0, Rotation2d.kZero);
	private SwerveModulePosition[] m_lastPositions = getModulePositions();

	/** Simulated robot. Null on the real robot. */
	private DrivetrainSim m_simulation;

	// ---------- Constructor ----------

	/** Creates the drivetrain and warns the driver if the safety is on. */
	public Drivetrain() {
		SmartDashboard.putBoolean(kSafetySwitch, RobotBase.isReal() && Constants.kSafetyOnAtStart);

		if (!canDrive()) {
			DriverStation.reportWarning(
					"Safety is ON, so the robot can't drive. Check the IDs in Constants.java, then turn Safety off on the dashboard",
					false);
		}

		if (RobotBase.isSimulation()) {
			m_simulation = new DrivetrainSim(
					m_estimatedPose,
					m_frontLeft.getSimulation(),
					m_frontRight.getSimulation(),
					m_backLeft.getSimulation(),
					m_backRight.getSimulation());
		}

		SmartDashboard.putData("Field", m_field);
		SmartDashboard.putData("Swerve", (Sendable) this::describeSwervePicture);
	}

	// ---------- Control ----------

	/**
	 * Drives relative to the field, no matter where the robot is facing.
	 *
	 * @param awaySpeed     meters per second, positive is away from the driver
	 * @param leftSpeed     meters per second, positive is the driver's left
	 * @param rotationSpeed radians per second, positive is counterclockwise
	 */
	public void driveFieldRelative(double awaySpeed, double leftSpeed, double rotationSpeed) {
		ChassisSpeeds speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
				awaySpeed, leftSpeed, rotationSpeed, getHeading());

		drive(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond);
	}

	/**
	 * Drives relative to the front of the robot.
	 *
	 * @param forwardSpeed  meters per second, positive is forward
	 * @param leftSpeed     meters per second, positive is left
	 * @param rotationSpeed radians per second, positive is counterclockwise
	 */
	public void drive(double forwardSpeed, double leftSpeed, double rotationSpeed) {
		// Never move motors while the safety is on
		if (!canDrive()) {
			stop();
			return;
		}

		// Corrects the sideways drift when driving and turning together
		ChassisSpeeds speeds = ChassisSpeeds.discretize(forwardSpeed, leftSpeed, rotationSpeed, kLoopSeconds);

		SwerveModuleState[] states = m_kinematics.toSwerveModuleStates(speeds);

		// If one wheel would be too fast, slow all of them down equally
		SwerveDriveKinematics.desaturateWheelSpeeds(states, Constants.kMaxSpeedMetersPerSecond);

		// Same order as the wheel positions in m_kinematics
		m_frontLeft.setDesiredState(states[0]);
		m_frontRight.setDesiredState(states[1]);
		m_backLeft.setDesiredState(states[2]);
		m_backRight.setDesiredState(states[3]);
	}

	/**
	 * Turns the wheels into an X, so the robot is hard to push. Call this
	 * repeatedly.
	 */
	public void lockWheels() {
		if (!canDrive()) {
			stop();
			return;
		}

		m_frontLeft.pointTo(Rotation2d.fromDegrees(45));
		m_frontRight.pointTo(Rotation2d.fromDegrees(-45));
		m_backLeft.pointTo(Rotation2d.fromDegrees(-45));
		m_backRight.pointTo(Rotation2d.fromDegrees(45));
	}

	/**
	 * The robot drives only when the dashboard's Safety switch is off. If it's
	 * missing, it counts as on.
	 */
	private boolean canDrive() {
		return !SmartDashboard.getBoolean(kSafetySwitch, true);
	}

	/**
	 * Turns Safety on if it's off, or off if it's on. The dashboard switch moves
	 * too.
	 */
	public void toggleSafety() {
		SmartDashboard.putBoolean(kSafetySwitch, canDrive());
	}

	/** Turns all the wheels to 0, straight forward, without driving. Call this repeatedly. */
	public void pointWheelsForward() {
		if (!canDrive()) {
			stop();
			return;
		}

		m_frontLeft.pointToZero();
		m_frontRight.pointToZero();
		m_backLeft.pointToZero();
		m_backRight.pointToZero();
	}

	/** Stops all the motors. */
	public void stop() {
		m_frontLeft.stop();
		m_frontRight.stop();
		m_backLeft.stop();
		m_backRight.stop();
	}

	/**
	 * Gets the direction the robot is facing. 0 is the direction it faced when the
	 * code started, or
	 * when resetHeading() was last called.
	 *
	 * @return the heading, positive is counterclockwise (left)
	 */
	public Rotation2d getHeading() {
		return m_estimatedPose.getRotation();
	}

	/**
	 * Makes the direction the robot is facing now the new 0, which means away from
	 * the driver.
	 */
	public void resetHeading() {
		m_estimatedPose = new Pose2d(m_estimatedPose.getTranslation(), Rotation2d.kZero);
	}

	/**
	 * Gets the distance and angle of every wheel, in the same order as
	 * m_kinematics.
	 */
	private SwerveModulePosition[] getModulePositions() {
		return new SwerveModulePosition[] {
				m_frontLeft.getPosition(),
				m_frontRight.getPosition(),
				m_backLeft.getPosition(),
				m_backRight.getPosition()
		};
	}

	// ---------- Periodic ----------

	/** Updates the robot's position and the dashboard. */
	@Override
	public void periodic() {
		updateEstimatedPose();

		SmartDashboard.putBoolean("Driving allowed", canDrive());
		showWheel("Front left", m_frontLeft);
		showWheel("Front right", m_frontRight);
		showWheel("Back left", m_backLeft);
		showWheel("Back right", m_backRight);
	}

	/**
	 * Moves the simulated robot and shows where it really is. Runs only in
	 * simulation.
	 */
	@Override
	public void simulationPeriodic() {
		m_simulation.update();
		m_field.getObject("SimulatedRobot").setPose(m_simulation.getPose());
	}

	/**
	 * Shows one wheel's angle in degrees, and if its motors and CANcoder are
	 * connected.
	 */
	private void showWheel(String name, SwerveModule module) {
		SmartDashboard.putString(name + " angle", String.format("%.2f", getAngleDegrees(module)));
		SmartDashboard.putBoolean(name + " encoder connected", module.isEncoderConnected());
		SmartDashboard.putBoolean(name + " drive motor connected", module.isDriveMotorConnected());
		SmartDashboard.putBoolean(name + " steering motor connected", module.isTurningMotorConnected());
	}

	/**
	 * Describes the wheels for the swerve picture in Elastic. The names must stay
	 * exactly like this.
	 */
	private void describeSwervePicture(SendableBuilder builder) {
		builder.setSmartDashboardType("SwerveDrive");
		describeWheel(builder, "Front Left", m_frontLeft);
		describeWheel(builder, "Front Right", m_frontRight);
		describeWheel(builder, "Back Left", m_backLeft);
		describeWheel(builder, "Back Right", m_backRight);
		builder.addDoubleProperty("Robot Angle", () -> getHeading().getDegrees(), null);
	}

	private void describeWheel(SendableBuilder builder, String name, SwerveModule module) {
		builder.addDoubleProperty(name + " Angle", () -> getAngleDegrees(module), null);
		builder.addDoubleProperty(name + " Velocity", () -> module.getState().speedMetersPerSecond, null);
	}

	/** Gets a wheel's angle: 0 is forward, 90 is left. */
	private double getAngleDegrees(SwerveModule module) {
		return Math.toDegrees(module.getTurningEncoderRadians());
	}

	/**
	 * Calculates where the robot is and shows it on the field map. The wheels
	 * measure the distance. The
	 * T265 measures the turning, or the wheels do when it is not working.
	 */
	private void updateEstimatedPose() {
		SwerveModulePosition[] positions = getModulePositions();
		Twist2d movement = m_kinematics.toTwist2d(m_lastPositions, positions);

		Rotation2d gyroYaw = m_gyro.isWorking() ? m_gyro.getYaw() : null;
		if (gyroYaw != null && m_lastGyroYaw != null) {
			movement.dtheta = gyroYaw.minus(m_lastGyroYaw).getRadians();
		}
		m_lastGyroYaw = gyroYaw;

		m_estimatedPose = m_estimatedPose.exp(movement);
		m_lastPositions = positions;
		m_field.setRobotPose(m_estimatedPose);
		SmartDashboard.putNumber("Robot direction", getHeading().getDegrees());
		SmartDashboard.putBoolean("T265 working", gyroYaw != null);
	}
}

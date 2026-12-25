package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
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

	// ---------- Modules ----------

	private final SwerveModule m_frontLeft = new SwerveModule(
			FrontLeft.kDriveMotorId,
			FrontLeft.kTurningMotorId,
			FrontLeft.kEncoderId,
			Math.toRadians(FrontLeft.kEncoderOffsetDegrees),
			FrontLeft.kDriveDirection);

	private final SwerveModule m_frontRight = new SwerveModule(
			FrontRight.kDriveMotorId,
			FrontRight.kTurningMotorId,
			FrontRight.kEncoderId,
			Math.toRadians(FrontRight.kEncoderOffsetDegrees),
			FrontRight.kDriveDirection);

	private final SwerveModule m_backLeft = new SwerveModule(
			BackLeft.kDriveMotorId,
			BackLeft.kTurningMotorId,
			BackLeft.kEncoderId,
			Math.toRadians(BackLeft.kEncoderOffsetDegrees),
			BackLeft.kDriveDirection);

	private final SwerveModule m_backRight = new SwerveModule(
			BackRight.kDriveMotorId,
			BackRight.kTurningMotorId,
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

	/** Estimated from the wheels only, so it slowly becomes less accurate when they slip. */
	private Pose2d m_estimatedPose = new Pose2d(3.0, 4.0, Rotation2d.kZero);
	private SwerveModulePosition[] m_lastPositions = getModulePositions();

	// ---------- Constructor ----------

	/** Creates the drivetrain and warns the driver if the IDs were not filled in. */
	public Drivetrain() {
		if (!canDrive()) {
			DriverStation.reportWarning(
					"Driving is OFF: fill in Constants.java, then set kIdsAreSet to true", false);
		}

		SmartDashboard.putData("Field", m_field);
	}

	// ---------- Control ----------

	/**
	 * Drives relative to the front of the robot.
	 *
	 * @param forwardSpeed meters per second, positive is forward
	 * @param leftSpeed meters per second, positive is left
	 * @param rotationSpeed radians per second, positive is counterclockwise
	 */
	public void drive(double forwardSpeed, double leftSpeed, double rotationSpeed) {
		// Never move motors while the IDs are still placeholders
		if (!canDrive()) {
			stop();
			return;
		}

		SwerveModuleState[] states =
				m_kinematics.toSwerveModuleStates(new ChassisSpeeds(forwardSpeed, leftSpeed, rotationSpeed));

		// If one wheel would be too fast, slow all of them down equally
		SwerveDriveKinematics.desaturateWheelSpeeds(states, Constants.kMaxSpeedMetersPerSecond);

		// Same order as the wheel positions in m_kinematics
		m_frontLeft.setDesiredState(states[0]);
		m_frontRight.setDesiredState(states[1]);
		m_backLeft.setDesiredState(states[2]);
		m_backRight.setDesiredState(states[3]);
	}

	/** The real robot drives only after the IDs are set. The simulation can always drive. */
	private boolean canDrive() {
		return Constants.kIdsAreSet || RobotBase.isSimulation();
	}

	/** Stops all the motors. */
	public void stop() {
		m_frontLeft.stop();
		m_frontRight.stop();
		m_backLeft.stop();
		m_backRight.stop();
	}

	/**
	 * Gets the direction the robot is facing. 0 is the direction it faced when the code started.
	 *
	 * @return the heading, positive is counterclockwise (left)
	 */
	public Rotation2d getHeading() {
		// TODO: use the T265 instead of the wheels, because wheels slip
		return m_estimatedPose.getRotation();
	}

	/** Gets the distance and angle of every wheel, in the same order as m_kinematics. */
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

		// Wheel angles, for measuring the encoder offsets
		SmartDashboard.putNumber("Front left angle", Math.toDegrees(m_frontLeft.getTurningEncoderRadians()));
		SmartDashboard.putNumber("Front right angle", Math.toDegrees(m_frontRight.getTurningEncoderRadians()));
		SmartDashboard.putNumber("Back left angle", Math.toDegrees(m_backLeft.getTurningEncoderRadians()));
		SmartDashboard.putNumber("Back right angle", Math.toDegrees(m_backRight.getTurningEncoderRadians()));
	}

	/** Calculates where the robot is from the wheel movement, and shows it on the field map. */
	private void updateEstimatedPose() {
		SwerveModulePosition[] positions = getModulePositions();
		m_estimatedPose = m_estimatedPose.exp(m_kinematics.toTwist2d(m_lastPositions, positions));
		m_lastPositions = positions;
		m_field.setRobotPose(m_estimatedPose);
	}
}

package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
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
			FrontLeft.kEncoderPort,
			Math.toRadians(FrontLeft.kEncoderOffsetDegrees),
			FrontLeft.kDriveDirection);

	private final SwerveModule m_frontRight = new SwerveModule(
			FrontRight.kDriveMotorId,
			FrontRight.kTurningMotorId,
			FrontRight.kEncoderPort,
			Math.toRadians(FrontRight.kEncoderOffsetDegrees),
			FrontRight.kDriveDirection);

	private final SwerveModule m_backLeft = new SwerveModule(
			BackLeft.kDriveMotorId,
			BackLeft.kTurningMotorId,
			BackLeft.kEncoderPort,
			Math.toRadians(BackLeft.kEncoderOffsetDegrees),
			BackLeft.kDriveDirection);

	private final SwerveModule m_backRight = new SwerveModule(
			BackRight.kDriveMotorId,
			BackRight.kTurningMotorId,
			BackRight.kEncoderPort,
			Math.toRadians(BackRight.kEncoderOffsetDegrees),
			BackRight.kDriveDirection);

	// ---------- Kinematics ----------

	/** Wheel positions from the robot's center: +X is forward, +Y is left. */
	private final SwerveDriveKinematics m_kinematics = new SwerveDriveKinematics(
			new Translation2d(Constants.kFrontToBackMeters / 2, Constants.kLeftToRightMeters / 2),
			new Translation2d(Constants.kFrontToBackMeters / 2, -Constants.kLeftToRightMeters / 2),
			new Translation2d(-Constants.kFrontToBackMeters / 2, Constants.kLeftToRightMeters / 2),
			new Translation2d(-Constants.kFrontToBackMeters / 2, -Constants.kLeftToRightMeters / 2));

	// ---------- Constructor ----------

	/** Creates the drivetrain and warns the driver if the IDs were not filled in. */
	public Drivetrain() {
		if (!Constants.kIdsAreSet) {
			DriverStation.reportWarning(
					"Driving is OFF: fill in Constants.java, then set kIdsAreSet to true", false);
		}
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
		if (!Constants.kIdsAreSet) {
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

	/** Stops all the motors. */
	public void stop() {
		m_frontLeft.stop();
		m_frontRight.stop();
		m_backLeft.stop();
		m_backRight.stop();
	}

	// ---------- Periodic ----------

	/** Shows the wheel angles on the dashboard, for measuring the encoder offsets. */
	@Override
	public void periodic() {
		SmartDashboard.putNumber("Front left angle", Math.toDegrees(m_frontLeft.getTurningEncoderRadians()));
		SmartDashboard.putNumber("Front right angle", Math.toDegrees(m_frontRight.getTurningEncoderRadians()));
		SmartDashboard.putNumber("Back left angle", Math.toDegrees(m_backLeft.getTurningEncoderRadians()));
		SmartDashboard.putNumber("Back right angle", Math.toDegrees(m_backRight.getTurningEncoderRadians()));
	}
}

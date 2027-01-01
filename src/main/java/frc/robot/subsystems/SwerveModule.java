package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.util.datalog.FloatLogEntry;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

/**
 * One swerve module: a drive motor that spins the wheel, a turning motor that steers it, and a
 * CANcoder that measures the steering angle.
 */
public class SwerveModule extends SubsystemBase {

	// ---------- Hardware ----------

	private final TalonFX m_driveMotor;
	private final TalonFX m_turningMotor;
	private final CANcoder m_turningEncoder;

	/** Simulated hardware. Null on the real robot. */
	private SwerveModuleSim m_simulation;

	// ---------- Module settings ----------

	/** Added to the encoder angle to correct its zero position, in radians. */
	private double turningMotorOffsetRadians;

	/** Drive direction: 1.0 is normal, -1.0 is reversed. */
	private double m_driveMotorGain;

	// ---------- Controllers ----------

	/** Corrects the wheel speed. */
	private final PIDController m_drivePIDController =
			new PIDController(Constants.kPModuleDriveController, 0, 0);

	/** Corrects the steering angle, in radians. */
	private final PIDController m_turningPIDController =
			new PIDController(Constants.kPModuleTurningController, 0, 0.0001);

	// ---------- Recording ----------

	private final MotorRecorder m_driveRecorder;
	private final MotorRecorder m_turningRecorder;
	private final FloatLogEntry m_angleLog;
	private final FloatLogEntry m_targetAngleLog;
	private final FloatLogEntry m_targetSpeedLog;

	/** The last power sent to each motor, from -1.0 to 1.0. */
	private double m_drivePower = 0.0;
	private double m_turningPower = 0.0;

	// ---------- Constructor ----------

	/**
	 * Creates a swerve module and configures its motors and sensors.
	 *
	 * @param name the wheel's name in the recording, for example "Back right"
	 * @param driveMotorChannel CAN ID of the drive motor
	 * @param turningMotorChannel CAN ID of the turning motor
	 * @param encoderId CAN ID of the turning encoder
	 * @param turningMotorOffsetRadians correction added to the encoder angle, in radians
	 * @param driveMotorGain drive direction: 1.0 is normal, -1.0 reverses the motor
	 */
	public SwerveModule(
			String name,
			int driveMotorChannel,
			int turningMotorChannel,
			int encoderId,
			double turningMotorOffsetRadians,
			double driveMotorGain) {

		// Motors
		m_driveMotor = new TalonFX(driveMotorChannel, new CANBus(Constants.kCanBusName));
		m_turningMotor = new TalonFX(turningMotorChannel, new CANBus(Constants.kCanBusName));

		setUpMotor(m_driveMotor, Constants.kDriveMotorCurrentLimit, Constants.kDriveBatteryCurrentLimit);
		setUpMotor(m_turningMotor, Constants.kTurningMotorCurrentLimit, Constants.kTurningBatteryCurrentLimit);

		// Module settings
		this.turningMotorOffsetRadians = turningMotorOffsetRadians;
		m_driveMotorGain = driveMotorGain;

		// Turning encoder
		m_turningEncoder = new CANcoder(encoderId, new CANBus(Constants.kCanBusName));

		// Recording
		m_driveRecorder = new MotorRecorder(m_driveMotor, name + " drive");
		m_turningRecorder = new MotorRecorder(m_turningMotor, name + " turning");
		m_angleLog = new FloatLogEntry(DataLogManager.getLog(), "Wheels/" + name + "/Angle");
		m_targetAngleLog = new FloatLogEntry(DataLogManager.getLog(), "Wheels/" + name + "/Target angle");
		m_targetSpeedLog = new FloatLogEntry(DataLogManager.getLog(), "Wheels/" + name + "/Target speed");

		// Angles wrap around, so let the PID take the shortest path across the -PI/PI boundary
		m_turningPIDController.enableContinuousInput(-Math.PI, Math.PI);

		if (RobotBase.isSimulation()) {
			m_simulation = new SwerveModuleSim(
					m_driveMotor, m_turningMotor, m_turningEncoder, turningMotorOffsetRadians, driveMotorGain);
		}
	}

	/**
	 * Replaces all the settings saved inside the motor, because another program may have changed them.
	 * Also makes its measured position start at 0.
	 */
	private static void setUpMotor(TalonFX motor, double motorAmps, double batteryAmps) {
		TalonFXConfiguration settings = new TalonFXConfiguration();

		// Brake mode: the motor resists movement when it is not powered
		settings.MotorOutput.NeutralMode = NeutralModeValue.Brake;

		// In simulation, SwerveModuleSim calculates these limits instead
		settings.CurrentLimits.StatorCurrentLimitEnable = RobotBase.isReal();
		settings.CurrentLimits.StatorCurrentLimit = motorAmps;
		settings.CurrentLimits.SupplyCurrentLimitEnable = RobotBase.isReal();
		settings.CurrentLimits.SupplyCurrentLimit = batteryAmps;

		warnIfFailed(motor.getConfigurator().apply(settings), "motor", motor.getDeviceID());
		motor.setPosition(0.0);
	}

	/** Shows a warning in the Driver Station if a device did not accept its settings. */
	private static void warnIfFailed(StatusCode result, String device, int id) {
		if (!result.isOK()) {
			DriverStation.reportWarning(
					"Can't set up " + device + " ID " + id + ": " + result.getName() + ". Check its power, CAN wires and ID.", false);
		}
	}

	// ---------- Commands ----------

	/**
	 * Example command from the WPILib template. It does nothing yet.
	 *
	 * @return a command that runs once
	 */
	public Command exampleMethodCommand() {
		// runOnce() automatically makes the command require this subsystem
		return runOnce(
				() -> {
					/* one-time action goes here */
				});
	}

	// ---------- Sensor readings ----------

	/**
	 * Reads the steering angle from the absolute encoder.
	 *
	 * @return the wheel angle in radians, from 0 up to 2*PI
	 */
	public double getTurningEncoderRadians() {
		// The CANcoder returns turns, so convert to radians and correct the zero position
		double angle = m_turningEncoder.getAbsolutePosition().getValueAsDouble() * 2.0 * Math.PI
				+ turningMotorOffsetRadians;

		// Keep the angle within one full turn
		angle %= 2.0 * Math.PI;

		if (angle < 0.0) {
			angle += 2.0 * Math.PI;
		}

		return angle;
	}

	/** Checks if the CANcoder is sending data. If not, its angle can't be trusted. */
	public boolean isEncoderConnected() {
		return m_turningEncoder.isConnected();
	}

	/** Checks if the drive motor is sending data. */
	public boolean isDriveMotorConnected() {
		return m_driveMotor.isConnected();
	}

	/** Checks if the turning motor is sending data. */
	public boolean isTurningMotorConnected() {
		return m_turningMotor.isConnected();
	}

	/** Gets the measured wheel speed, in meters per second. */
	private double getDriveSpeedMetersPerSecond() {
		// Phoenix 6 returns motor rotations per second. The gain corrects a reversed motor.
		return m_driveMotor.getVelocity().getValueAsDouble()
				* Constants.kDriveMetersPerMotorRotation
				* m_driveMotorGain;
	}

	/**
	 * Gets the current speed and angle of the module.
	 *
	 * @return the measured module state
	 */
	public SwerveModuleState getState() {
		return new SwerveModuleState(
				getDriveSpeedMetersPerSecond(),
				new Rotation2d(getTurningEncoderRadians()));
	}

	/**
	 * Gets the distance driven and the current angle of the module.
	 *
	 * @return the measured module position
	 */
	public SwerveModulePosition getPosition() {
		return new SwerveModulePosition(
				m_driveMotor.getPosition().getValueAsDouble()
						* Constants.kDriveMetersPerMotorRotation
						* m_driveMotorGain,
				new Rotation2d(getTurningEncoderRadians()));
	}

	// ---------- Control ----------

	/**
	 * Drives the module toward a speed and angle. Call this repeatedly while driving.
	 *
	 * @param desiredState target speed (meters per second) and angle; this object may be modified
	 */
	public void setDesiredState(SwerveModuleState desiredState) {
		SwerveModuleState state = desiredState;

		// Without its angle, the wheel could spin around without stopping
		if (!isEncoderConnected()) {
			stop();
			return;
		}

		// Prevent jittering at very low speeds
		if (Math.abs(state.speedMetersPerSecond) < 0.001) {
			stop();
			return;
		}

		// Limit the speed, forward and backward
		state.speedMetersPerSecond = MathUtil.clamp(
				state.speedMetersPerSecond,
				-Constants.kMaxSpeedMetersPerSecond,
				Constants.kMaxSpeedMetersPerSecond);

		// Reverse the wheel instead of turning it more than 90 degrees
		final Rotation2d currentAngle = new Rotation2d(getTurningEncoderRadians());
		state.optimize(currentAngle);

		// Drive slowly until the wheel points the right way, so the wheels don't push against each other
		state.cosineScale(currentAngle);

		// Drive: PID correction for the speed error
		final double driveOutput = m_drivePIDController.calculate(
				getDriveSpeedMetersPerSecond(),
				state.speedMetersPerSecond);

		// Drive: base output, as a fraction of the maximum speed
		final double driveFeedForward = state.speedMetersPerSecond / Constants.kMaxSpeedMetersPerSecond;

		// Send the outputs to the motors (-1.0 is full reverse, 1.0 is full forward)
		m_drivePower = MathUtil.clamp((driveOutput + driveFeedForward) * m_driveMotorGain, -1.0, 1.0);
		m_driveMotor.set(m_drivePower);
		m_targetSpeedLog.update((float) state.speedMetersPerSecond);
		turnWheelTo(state.angle);
	}

	/**
	 * Points the wheel without driving. Call this repeatedly.
	 *
	 * @param angle the direction of the wheel, or its opposite if that is closer
	 */
	public void pointTo(Rotation2d angle) {
		if (!isEncoderConnected()) {
			stop();
			return;
		}

		SwerveModuleState state = new SwerveModuleState(0.0, angle);
		state.optimize(new Rotation2d(getTurningEncoderRadians()));

		m_drivePower = 0.0;
		m_driveMotor.stopMotor();
		m_targetSpeedLog.update(0.0f);
		turnWheelTo(state.angle);
	}

	/**
	 * Turns the wheel to exactly 0 without driving, never to 180. So if a wheel was zeroed backward, you
	 * can see it. Call this repeatedly.
	 */
	public void pointToZero() {
		if (!isEncoderConnected()) {
			stop();
			return;
		}

		m_drivePower = 0.0;
		m_driveMotor.stopMotor();
		m_targetSpeedLog.update(0.0f);
		turnWheelTo(Rotation2d.kZero);
	}

	/** Turns the wheel toward an angle, using PID correction for the angle error. */
	private void turnWheelTo(Rotation2d angle) {
		final double turnOutput = MathUtil.clamp(
				m_turningPIDController.calculate(getTurningEncoderRadians(), angle.getRadians()),
				-Constants.kSteeringPowerLimit,
				Constants.kSteeringPowerLimit);

		m_turningPower = turnOutput * Constants.kTurningDirection;
		m_turningMotor.set(m_turningPower);
		m_targetAngleLog.update((float) MathUtil.inputModulus(angle.getDegrees(), 0.0, 360.0));
	}

	/** Stops both motors. */
	public void stop() {
		m_drivePower = 0.0;
		m_turningPower = 0.0;
		m_targetSpeedLog.update(0.0f);
		m_driveMotor.stopMotor();
		m_turningMotor.stopMotor();
	}

	// ---------- Periodic ----------

	/** Records both motors and the wheel's angle. Runs once per scheduler loop. */
	@Override
	public void periodic() {
		m_driveRecorder.record(m_drivePower);
		m_turningRecorder.record(m_turningPower);
		m_angleLog.update((float) Math.toDegrees(getTurningEncoderRadians()));
	}

	/** Gets the simulated hardware, for DrivetrainSim. Null on the real robot. */
	SwerveModuleSim getSimulation() {
		return m_simulation;
	}
}

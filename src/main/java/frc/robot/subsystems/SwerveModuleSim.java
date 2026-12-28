package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants;

/**
 * Pretends to be the hardware of one swerve module. Used only in simulation.
 *
 * <p>It reads the voltage the robot code sends to the motors, calculates how the wheel spins and
 * steers, and writes the result back to the simulated motors and encoder. DrivetrainSim calculates
 * the grip between the wheel and the floor.
 */
class SwerveModuleSim {

	// ---------- Guesses. Measure them on the real robot. ----------

	/** Motor voltage lost to friction. 0 turns friction off. */
	private static final double kDriveFrictionVolts = 0.15;
	private static final double kSteeringFrictionVolts = 0.15;

	/** How hard it is to spin the wheel and to steer it, including the motors, in kg m^2. */
	private static final double kWheelInertia = 0.003;
	private static final double kSteeringInertia = 0.004;

	/** The motors limit their own current, in amps. */
	private static final double kCurrentLimit = 120.0;

	// ---------- Motors ----------

	private static final DCMotor kDriveMotor = DCMotor.getKrakenX60(1);
	private static final DCMotor kTurningMotor = DCMotor.getKrakenX44(1);

	private static final double kDriveFrictionTorque =
			getTorque(kDriveMotor, kDriveFrictionVolts, 0.0, Constants.kDriveGearRatio);
	private static final double kSteeringFrictionTorque =
			getTorque(kTurningMotor, kSteeringFrictionVolts, 0.0, Constants.kSimTurningGearRatio);

	private final TalonFXSimState m_driveMotor;
	private final TalonFXSimState m_turningMotor;
	private final CANcoderSimState m_turningEncoder;
	private final double m_encoderOffsetRadians;
	private final double m_driveDirection;

	// ---------- Movement, in radians and radians per second ----------

	private double m_driveVolts;
	private double m_steeringVolts;
	private double m_wheelPosition;
	private double m_wheelVelocity;
	private double m_steeringAngle;
	private double m_steeringVelocity;

	/** Connects the simulation to the module's motors and encoder. */
	SwerveModuleSim(
			TalonFX driveMotor,
			TalonFX turningMotor,
			CANcoder encoder,
			double encoderOffsetRadians,
			double driveDirection) {
		m_driveMotor = driveMotor.getSimState();
		m_turningMotor = turningMotor.getSimState();
		m_turningEncoder = encoder.getSimState();
		m_encoderOffsetRadians = encoderOffsetRadians;
		m_driveDirection = driveDirection;
		writeSensors();
	}

	/** Gets the direction the wheel points, in radians. 0 is the front of the robot. */
	double getSteeringAngle() {
		return m_steeringAngle;
	}

	/** Gets how fast the outside of the wheel moves, in meters per second. */
	double getWheelSpeed() {
		return m_wheelVelocity * Constants.kWheelDiameterMeters / 2;
	}

	/** Gets the current both motors take from the battery, in amps. */
	double getBatteryCurrent(double batteryVolts) {
		double drive = getCurrent(
				kDriveMotor, m_driveVolts, m_wheelVelocity, Constants.kDriveGearRatio);
		double steering = getCurrent(
				kTurningMotor, m_steeringVolts, m_steeringVelocity, Constants.kSimTurningGearRatio);
		return Math.max((drive * m_driveVolts + steering * m_steeringVolts) / batteryVolts, 0.0);
	}

	/** Reads the voltages the robot code is sending to the motors. */
	void readMotors(double batteryVolts) {
		m_driveMotor.setSupplyVoltage(batteryVolts);
		m_turningMotor.setSupplyVoltage(batteryVolts);
		m_turningEncoder.setSupplyVoltage(batteryVolts);

		m_driveVolts = m_driveMotor.getMotorVoltage() * m_driveDirection;
		m_steeringVolts = m_turningMotor.getMotorVoltage() * Constants.kTurningDirection;
	}

	/**
	 * Moves the wheel forward in time.
	 *
	 * @param floorForce how hard the floor pushes the wheel, in newtons along its rolling direction
	 * @param seconds a very short time
	 */
	void update(double floorForce, double seconds) {
		double driveTorque = getTorque(
				kDriveMotor, m_driveVolts, m_wheelVelocity, Constants.kDriveGearRatio);
		double floorTorque = floorForce * Constants.kWheelDiameterMeters / 2;
		m_wheelVelocity += (driveTorque + floorTorque) / kWheelInertia * seconds;
		m_wheelVelocity = applyFriction(m_wheelVelocity, kDriveFrictionTorque / kWheelInertia * seconds);
		m_wheelPosition += m_wheelVelocity * seconds;

		double steeringTorque = getTorque(
				kTurningMotor, m_steeringVolts, m_steeringVelocity, Constants.kSimTurningGearRatio);
		m_steeringVelocity += steeringTorque / kSteeringInertia * seconds;
		m_steeringVelocity = applyFriction(
				m_steeringVelocity, kSteeringFrictionTorque / kSteeringInertia * seconds);
		m_steeringAngle += m_steeringVelocity * seconds;
	}

	/** Writes the movement to the motors' built-in sensors and to the CANcoder. */
	void writeSensors() {
		writeMotor(m_driveMotor, m_wheelPosition, m_wheelVelocity,
				Constants.kDriveGearRatio * m_driveDirection);
		writeMotor(m_turningMotor, m_steeringAngle, m_steeringVelocity,
				Constants.kSimTurningGearRatio * Constants.kTurningDirection);

		// This is the reverse of SwerveModule.getTurningEncoderRadians()
		m_turningEncoder.setRawPosition(
				Units.radiansToRotations(m_steeringAngle - m_encoderOffsetRadians));
	}

	private static void writeMotor(
			TalonFXSimState motor, double position, double velocity, double gearRatio) {
		motor.setRawRotorPosition(Units.radiansToRotations(position) * gearRatio);
		motor.setRotorVelocity(Units.radiansToRotations(velocity) * gearRatio);
	}

	private static double getCurrent(DCMotor motor, double volts, double velocity, double gearRatio) {
		return MathUtil.clamp(
				motor.getCurrent(velocity * gearRatio, volts), -kCurrentLimit, kCurrentLimit);
	}

	/** Gets the torque after the gears, in newton meters. */
	private static double getTorque(DCMotor motor, double volts, double velocity, double gearRatio) {
		return motor.getTorque(getCurrent(motor, volts, velocity, gearRatio)) * gearRatio;
	}

	/** Friction slows movement down until it stops, but never pushes it backwards. */
	private static double applyFriction(double velocity, double maxChange) {
		return Math.copySign(Math.max(Math.abs(velocity) - maxChange, 0.0), velocity);
	}
}

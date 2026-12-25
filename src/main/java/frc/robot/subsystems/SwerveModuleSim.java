package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants;

/**
 * Pretends to be the hardware of one swerve module. Used only in simulation.
 *
 * <p>It reads the voltage the robot code sends to the motors, calculates how the wheel would move,
 * and writes the result back to the simulated motors and encoder.
 */
class SwerveModuleSim {

	/** Time between updates, in seconds. */
	private static final double kLoopSeconds = 0.02;

	private static final DCMotor kDriveMotor = DCMotor.getKrakenX60(1);
	private static final DCMotor kTurningMotor = DCMotor.getKrakenX44(1);

	// ---------- Simulated hardware ----------

	private final TalonFXSimState m_driveMotor;
	private final TalonFXSimState m_turningMotor;
	private final CANcoderSimState m_turningEncoder;
	private final double m_encoderOffsetRadians;

	// ---------- Physics ----------

	/** The drive wheel, carrying its share of the robot's weight. */
	private final DCMotorSim m_wheel = new DCMotorSim(
			LinearSystemId.createDCMotorSystem(kDriveMotor, wheelInertia(), Constants.kDriveGearRatio), kDriveMotor);

	/** The steering of the wheel. */
	private final DCMotorSim m_steering = new DCMotorSim(
			LinearSystemId.createDCMotorSystem(kTurningMotor, 0.004, Constants.kSimTurningGearRatio), kTurningMotor);

	/** Connects the simulation to the module's motors and encoder. */
	SwerveModuleSim(
			TalonFX driveMotor, TalonFX turningMotor, CANcoder encoder, double encoderOffsetRadians) {
		m_driveMotor = driveMotor.getSimState();
		m_turningMotor = turningMotor.getSimState();
		m_turningEncoder = encoder.getSimState();
		m_encoderOffsetRadians = encoderOffsetRadians;
		writeEncoder();
	}

	/** Moves the simulation forward by one loop. */
	void update() {
		double battery = RobotController.getBatteryVoltage();
		m_driveMotor.setSupplyVoltage(battery);
		m_turningMotor.setSupplyVoltage(battery);
		m_turningEncoder.setSupplyVoltage(battery);

		// Motor voltage in, movement out
		m_wheel.setInputVoltage(m_driveMotor.getMotorVoltage());
		m_steering.setInputVoltage(m_turningMotor.getMotorVoltage() * Constants.kTurningDirection);
		m_wheel.update(kLoopSeconds);
		m_steering.update(kLoopSeconds);

		// Write the movement back to the motors' built-in sensors, in motor rotations
		writeMotor(m_driveMotor, m_wheel, Constants.kDriveGearRatio);
		writeMotor(m_turningMotor, m_steering, Constants.kSimTurningGearRatio * Constants.kTurningDirection);
		writeEncoder();
	}

	private void writeMotor(TalonFXSimState motor, DCMotorSim physics, double gearRatio) {
		motor.setRawRotorPosition(physics.getAngularPositionRotations() * gearRatio);
		motor.setRotorVelocity(Units.radiansToRotations(physics.getAngularVelocityRadPerSec()) * gearRatio);
	}

	/** Sets the encoder position. This is the reverse of SwerveModule.getTurningEncoderRadians(). */
	private void writeEncoder() {
		m_turningEncoder.setRawPosition(
				Units.radiansToRotations(m_steering.getAngularPositionRad() - m_encoderOffsetRadians));
	}

	private static double wheelInertia() {
		double wheelRadius = Constants.kWheelDiameterMeters / 2;
		return Constants.kSimRobotMassKg / 4 * wheelRadius * wheelRadius;
	}
}

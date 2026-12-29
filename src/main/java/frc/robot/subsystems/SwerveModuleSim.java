package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.motorsims.SimulatedBattery;
import org.ironmaple.simulation.motorsims.SimulatedMotorController.GenericMotorController;

/**
 * Connects the robot code's motors and encoder to one simulated swerve module. Used only in
 * simulation.
 *
 * <p>The physics gets the voltage that the robot code sends to the motors. The robot code gets the
 * movement back, through the motors' built-in sensors and the CANcoder.
 */
class SwerveModuleSim {

	private final TalonFXSimState m_driveMotor;
	private final TalonFXSimState m_turningMotor;
	private final CANcoderSimState m_turningEncoder;
	private final double m_encoderOffsetRadians;
	private final double m_driveDirection;

	private SwerveModuleSimulation m_physics;
	private GenericMotorController m_drivePhysics;
	private GenericMotorController m_turningPhysics;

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
	}

	/** Connects to the physics. The motors have the same current limits as on the real robot. */
	void connect(SwerveModuleSimulation physics) {
		m_physics = physics;
		m_drivePhysics = physics.useGenericMotorControllerForDrive()
				.withCurrentLimit(Amps.of(Constants.kDriveMotorCurrentLimit));
		m_turningPhysics = physics.useGenericControllerForSteer()
				.withCurrentLimit(Amps.of(Constants.kTurningMotorCurrentLimit));
		physics.useDriveMotorController(this::updateDriveMotor);
		physics.useSteerMotorController(this::updateTurningMotor);
	}

	/** Gets how fast the outside of the wheel moves, in meters per second. */
	double getWheelSpeed() {
		return m_physics.getDriveWheelFinalSpeed().in(RadiansPerSecond)
				* Constants.kWheelDiameterMeters / 2;
	}

	/** The physics calls this many times in every loop. */
	private Voltage updateDriveMotor(
			Angle wheelAngle, AngularVelocity wheelSpeed, Angle motorAngle, AngularVelocity motorSpeed) {
		m_drivePhysics.requestVoltage(
				moveMotor(m_driveMotor, motorAngle, motorSpeed, m_driveDirection));
		return m_drivePhysics.updateControlSignal(wheelAngle, wheelSpeed, motorAngle, motorSpeed);
	}

	/** The physics calls this many times in every loop. */
	private Voltage updateTurningMotor(
			Angle steeringAngle, AngularVelocity steeringSpeed, Angle motorAngle, AngularVelocity motorSpeed) {
		// This is the reverse of SwerveModule.getTurningEncoderRadians()
		m_turningEncoder.setSupplyVoltage(SimulatedBattery.getBatteryVoltage());
		m_turningEncoder.setRawPosition(steeringAngle.minus(Radians.of(m_encoderOffsetRadians)));
		m_turningEncoder.setVelocity(steeringSpeed);

		m_turningPhysics.requestVoltage(
				moveMotor(m_turningMotor, motorAngle, motorSpeed, Constants.kTurningDirection));
		return m_turningPhysics.updateControlSignal(
				steeringAngle, steeringSpeed, motorAngle, motorSpeed);
	}

	/** Shows the movement to the motor's sensor, and gets the voltage the robot code sends to it. */
	private static Voltage moveMotor(
			TalonFXSimState motor, Angle angle, AngularVelocity speed, double direction) {
		motor.setSupplyVoltage(SimulatedBattery.getBatteryVoltage());
		motor.setRawRotorPosition(angle.times(direction));
		motor.setRotorVelocity(speed.times(direction));
		return motor.getMotorVoltageMeasure().times(direction);
	}
}

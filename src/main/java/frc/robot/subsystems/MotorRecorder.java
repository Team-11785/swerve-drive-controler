package frc.robot.subsystems;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.util.datalog.BooleanLogEntry;
import edu.wpi.first.util.datalog.DataLog;
import edu.wpi.first.util.datalog.FloatLogEntry;
import edu.wpi.first.util.datalog.IntegerLogEntry;
import edu.wpi.first.wpilibj.DataLogManager;

/**
 * Writes what one motor does into the recording, so we can look at it later in AdvantageScope.
 *
 * <p>If the motor loses power, "Connected" turns false and "Restarts" goes up when it comes back. If
 * only its CAN wires disconnect, "Connected" turns false but "Restarts" stays the same.
 */
class MotorRecorder {

	private final TalonFX m_motor;

	// ---------- What the motor measures ----------

	private final StatusSignal<Voltage> m_voltage;
	private final StatusSignal<AngularVelocity> m_speed;
	private final StatusSignal<Current> m_current;
	private final StatusSignal<Voltage> m_supplyVoltage;

	// ---------- Lines in the recording ----------

	private final FloatLogEntry m_askedPowerLog;
	private final FloatLogEntry m_voltageLog;
	private final FloatLogEntry m_speedLog;
	private final FloatLogEntry m_currentLog;
	private final FloatLogEntry m_supplyVoltageLog;
	private final BooleanLogEntry m_connectedLog;
	private final IntegerLogEntry m_restartsLog;

	private int m_restarts = 0;

	/**
	 * Creates a recorder for one motor.
	 *
	 * @param motor the motor to record
	 * @param name for example "Back right turning"
	 */
	MotorRecorder(TalonFX motor, String name) {
		m_motor = motor;
		m_voltage = motor.getMotorVoltage(false);
		m_speed = motor.getVelocity(false);
		m_current = motor.getStatorCurrent(false);
		m_supplyVoltage = motor.getSupplyVoltage(false);

		// Starting up counts as a restart, so clear it
		motor.hasResetOccurred();

		DataLog log = DataLogManager.getLog();
		String folder = "Motors/" + name + " (ID " + motor.getDeviceID() + ")/";
		m_askedPowerLog = new FloatLogEntry(log, folder + "Asked power");
		m_voltageLog = new FloatLogEntry(log, folder + "Volts");
		m_speedLog = new FloatLogEntry(log, folder + "Rotations per second");
		m_currentLog = new FloatLogEntry(log, folder + "Amps");
		m_supplyVoltageLog = new FloatLogEntry(log, folder + "Power wire volts");
		m_connectedLog = new BooleanLogEntry(log, folder + "Connected");
		m_restartsLog = new IntegerLogEntry(log, folder + "Restarts");
	}

	/**
	 * Records the motor now. Call this repeatedly.
	 *
	 * @param askedPower the power the code asked for, from -1.0 to 1.0
	 */
	void record(double askedPower) {
		if (m_motor.hasResetOccurred()) {
			m_restarts++;
		}

		// false: don't fill the Driver Station with errors when the motor is disconnected
		m_voltage.refresh(false);
		m_speed.refresh(false);
		m_current.refresh(false);
		m_supplyVoltage.refresh(false);

		// update() writes only when the value changed, so the file stays small
		m_askedPowerLog.update((float) askedPower);
		m_voltageLog.update((float) m_voltage.getValueAsDouble());
		m_speedLog.update((float) m_speed.getValueAsDouble());
		m_currentLog.update((float) m_current.getValueAsDouble());
		m_supplyVoltageLog.update((float) m_supplyVoltage.getValueAsDouble());
		m_connectedLog.update(m_motor.isConnected());
		m_restartsLog.update(m_restarts);
	}
}
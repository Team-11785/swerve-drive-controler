package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import frc.robot.Constants;
import java.util.Random;

/**
 * Pretends to be the whole robot on the floor. Used only in simulation.
 *
 * <p>The robot has weight, so it needs time to speed up and stop. Each wheel can push only as hard as
 * its grip allows, and slips when the motors ask for more. The battery gets weaker under load.
 *
 * <p>Not simulated: walls, collisions, tipping, and weight moving between the wheels.
 */
class DrivetrainSim {

	/** How well the wheels grip the floor. A guess: about 1.1 on carpet, 0.5 on a smooth floor. */
	private static final double kTireGrip = 1.1;

	/** True: pretend the T265 is connected. False: the robot code must use only its wheels. */
	private static final boolean kSimulateT265 = true;

	/** Every 0.02 second loop is calculated in many small steps, because grip changes very fast. */
	private static final int kStepsPerLoop = 40;
	private static final double kStepSeconds = 0.02 / kStepsPerLoop;

	/** The wheel reaches its full grip when it slides this fast, in meters per second. */
	private static final double kFullGripSlideSpeed = 0.1;

	/** The most one wheel can push, in newtons. */
	private static final double kMaxPush = kTireGrip * Constants.kSimRobotMassKg * 9.81 / 4;

	/** How hard it is to turn the robot, in kg m^2. A guess: a box 20 cm bigger than the wheels. */
	private static final double kRobotInertia = Constants.kSimRobotMassKg / 12
			* (Math.pow(Constants.kFrontToBackMeters + 0.2, 2)
					+ Math.pow(Constants.kLeftToRightMeters + 0.2, 2));

	/** Wheel positions from the center: front left, front right, back left, back right. */
	private static final double[] kWheelForward = {
		Constants.kFrontToBackMeters / 2, Constants.kFrontToBackMeters / 2,
		-Constants.kFrontToBackMeters / 2, -Constants.kFrontToBackMeters / 2
	};
	private static final double[] kWheelLeft = {
		Constants.kLeftToRightMeters / 2, -Constants.kLeftToRightMeters / 2,
		Constants.kLeftToRightMeters / 2, -Constants.kLeftToRightMeters / 2
	};

	private final SwerveModuleSim[] m_modules;

	// ---------- Simulated T265, the same data as the team's t265-bridge ----------

	private final DoubleArrayPublisher m_cameraPose =
			NetworkTableInstance.getDefault().getDoubleArrayTopic("/T265/pose").publish();
	private final IntegerPublisher m_cameraConfidence =
			NetworkTableInstance.getDefault().getIntegerTopic("/T265/confidence").publish();
	private final Random m_random = new Random(0);
	private final Pose2d m_start;

	// ---------- Where the robot really is, on the field ----------

	private double m_x;
	private double m_y;
	private double m_heading;
	private double m_velocityX;
	private double m_velocityY;
	private double m_turnSpeed;

	/**
	 * Creates the simulated robot.
	 *
	 * @param start where the robot starts on the field
	 * @param modules front left, front right, back left, back right
	 */
	DrivetrainSim(Pose2d start, SwerveModuleSim... modules) {
		m_start = start;
		m_x = start.getX();
		m_y = start.getY();
		m_heading = start.getRotation().getRadians();
		m_modules = modules;
	}

	/** Gets where the robot really is. The robot code can only estimate this. */
	Pose2d getPose() {
		return new Pose2d(m_x, m_y, new Rotation2d(MathUtil.angleModulus(m_heading)));
	}

	/** Moves the simulation forward by one loop. */
	void update() {
		double batteryVolts = RoboRioSim.getVInVoltage();
		for (SwerveModuleSim module : m_modules) {
			module.readMotors(batteryVolts);
		}

		for (int i = 0; i < kStepsPerLoop; i++) {
			step();
		}

		double current = 0.0;
		for (SwerveModuleSim module : m_modules) {
			module.writeSensors();
			current += module.getBatteryCurrent(batteryVolts);
		}
		RoboRioSim.setVInVoltage(BatterySim.calculateDefaultBatteryLoadedVoltage(current));

		if (kSimulateT265) {
			writeCamera();
		}
	}

	/** Calculates the push of every wheel, then moves the robot a tiny bit. */
	private void step() {
		double cos = Math.cos(m_heading);
		double sin = Math.sin(m_heading);
		double forceX = 0.0;
		double forceY = 0.0;
		double torque = 0.0;

		for (int i = 0; i < m_modules.length; i++) {
			// From the robot's center to the wheel, and the wheel's direction, on the field
			double armX = kWheelForward[i] * cos - kWheelLeft[i] * sin;
			double armY = kWheelForward[i] * sin + kWheelLeft[i] * cos;
			double directionX = Math.cos(m_heading + m_modules[i].getSteeringAngle());
			double directionY = Math.sin(m_heading + m_modules[i].getSteeringAngle());

			// How the bottom of the wheel slides on the floor
			double wheelSpeed = m_modules[i].getWheelSpeed();
			double slideX = m_velocityX - m_turnSpeed * armY - wheelSpeed * directionX;
			double slideY = m_velocityY + m_turnSpeed * armX - wheelSpeed * directionY;

			// The floor pushes against the slide, but only up to the maximum grip
			double grip = kMaxPush / Math.max(Math.hypot(slideX, slideY), kFullGripSlideSpeed);
			double pushX = -slideX * grip;
			double pushY = -slideY * grip;

			forceX += pushX;
			forceY += pushY;
			torque += armX * pushY - armY * pushX;

			// The wheel feels the same push in the opposite direction
			m_modules[i].update(-(pushX * directionX + pushY * directionY), kStepSeconds);
		}

		m_velocityX += forceX / Constants.kSimRobotMassKg * kStepSeconds;
		m_velocityY += forceY / Constants.kSimRobotMassKg * kStepSeconds;
		m_turnSpeed += torque / kRobotInertia * kStepSeconds;
		m_x += m_velocityX * kStepSeconds;
		m_y += m_velocityY * kStepSeconds;
		m_heading += m_turnSpeed * kStepSeconds;
	}

	/** Sends the robot's movement since the start, with a little noise like a real camera. */
	private void writeCamera() {
		Pose2d movement = getPose().relativeTo(m_start);
		m_cameraPose.set(new double[] {
			movement.getX(),
			movement.getY(),
			movement.getRotation().getDegrees() + m_random.nextGaussian() * 0.02
		});
		m_cameraConfidence.set(3);
	}
}

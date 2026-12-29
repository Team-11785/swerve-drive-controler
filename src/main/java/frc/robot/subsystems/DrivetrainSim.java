package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import frc.robot.Constants;
import java.util.Random;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.seasonspecific.evergreen.ArenaEvergreen;
import org.team11785.starforge.swerve.DriveConfig;
import org.team11785.starforge.swerve.sim.ChassisPhysics;
import org.team11785.starforge.swerve.sim.MapleDrivetrainFactory;
import org.team11785.starforge.swerve.sim.MapleDrivetrainSpec;
import org.team11785.starforge.swerve.sim.SimulatedField;
import org.team11785.starforge.swerve.sim.SteerMotorModel;
import org.team11785.starforge.swerve.sim.SwerveModuleSimSpec;
import org.team11785.starforge.swerve.steer.SteerControlSpec;
import org.team11785.starforge.swerve.steer.SteerGains;

/**
 * Pretends to be the whole robot on a field, with the physics from the team's Starforge library.
 * Used only in simulation.
 *
 * <p>It simulates weight, friction, wheel grip and slipping, current limits, the battery, and
 * hitting the walls. The field is empty.
 */
class DrivetrainSim {

	// ---------- Guesses. Measure them on the real robot. ----------

	/** How well the wheels grip the floor: about 1.1 on carpet, 0.5 on a smooth floor. */
	private static final double kTireGrip = 1.1;

	/** Motor voltage lost to friction. */
	private static final double kDriveFrictionVolts = 0.15;
	private static final double kSteeringFrictionVolts = 0.15;

	/** How hard it is to steer one wheel, in kg m^2. Below 0.005 the physics doesn't work. */
	private static final double kSteeringInertia = 0.03;

	/** Size of the robot's outside, for hitting walls. */
	private static final double kRobotLengthMeters = Constants.kFrontToBackMeters + 0.2;
	private static final double kRobotWidthMeters = Constants.kLeftToRightMeters + 0.2;

	/** True: pretend the T265 is connected. False: the robot code must use only its wheels. */
	private static final boolean kSimulateT265 = false;

	// ---------- Physics ----------

	private final SwerveDriveSimulation m_robot;
	private final SimulatedField m_field;

	// ---------- Simulated T265, the same data as the team's t265-bridge ----------

	private final DoubleArrayPublisher m_cameraPose =
			NetworkTableInstance.getDefault().getDoubleArrayTopic("/T265/pose").publish();
	private final IntegerPublisher m_cameraConfidence =
			NetworkTableInstance.getDefault().getIntegerTopic("/T265/confidence").publish();
	private final Random m_random = new Random(0);
	private final Pose2d m_start;

	/**
	 * Creates the simulated robot.
	 *
	 * @param start where the robot starts on the field
	 * @param modules front left, front right, back left, back right
	 */
	DrivetrainSim(Pose2d start, SwerveModuleSim... modules) {
		m_start = start;
		m_robot = MapleDrivetrainFactory.create(describeRobot(), start);
		m_field = new SimulatedField(new ArenaEvergreen(false), m_robot);

		for (int i = 0; i < modules.length; i++) {
			modules[i].connect(m_robot.getModules()[i]);
		}
	}

	/** Gets where the robot really is. The robot code can only estimate this. */
	Pose2d getPose() {
		return m_robot.getSimulatedDriveTrainPose();
	}

	/** Moves the simulation forward by one loop. */
	void update() {
		m_field.step();

		if (kSimulateT265) {
			writeCamera();
		}
	}

	/** Gives Starforge the robot's measurements from Constants. */
	private static MapleDrivetrainSpec describeRobot() {
		double forward = Constants.kFrontToBackMeters / 2;
		double left = Constants.kLeftToRightMeters / 2;
		double wheelRadius = Constants.kWheelDiameterMeters / 2;
		DCMotor driveMotor = DCMotor.getKrakenX60(1);
		DCMotor turningMotor = DCMotor.getKrakenX44(1);

		DriveConfig drive = new DriveConfig(
				new Translation2d[] {
					new Translation2d(forward, left),
					new Translation2d(forward, -left),
					new Translation2d(-forward, left),
					new Translation2d(-forward, -left)
				},
				wheelRadius,
				Constants.kDriveGearRatio,
				Constants.kDriveMotorCurrentLimit,
				Constants.kMaxSpeedMetersPerSecond);

		SwerveModuleSimSpec module = new SwerveModuleSimSpec(
				driveMotor,
				turningMotor,
				Constants.kDriveGearRatio,
				Constants.kSimTurningGearRatio,
				kDriveFrictionVolts,
				kSteeringFrictionVolts,
				wheelRadius,
				Constants.kDriveMotorCurrentLimit,
				Constants.kTurningMotorCurrentLimit);

		// Starforge can steer the wheels too, but here our own SwerveModule does it
		SteerControlSpec notUsed = new SteerControlSpec(
				new SteerGains(0, 0, 0, 0, 0),
				null,
				new SteerMotorModel(turningMotor, Constants.kSimTurningGearRatio)
						.expectedKvVoltsPerRotPerSec());

		ChassisPhysics chassis = new ChassisPhysics(
				Constants.kSimRobotMassKg,
				kRobotLengthMeters,
				kRobotWidthMeters,
				kTireGrip,
				kSteeringInertia);

		return new MapleDrivetrainSpec(drive, module, notUsed, chassis, 0.0, COTS.ofPigeon2());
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

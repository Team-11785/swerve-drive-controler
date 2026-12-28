package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.RobotController;

/** Reads the robot's direction from the T265 camera. The team's t265-bridge program publishes it. */
class T265Gyro {

	/** The camera reports 0 (lost) to 3 (high). */
	private static final int kMinimumConfidence = 2;

	/** Older data than this is not trusted, in microseconds. */
	private static final long kMaxAgeMicros = 250_000;

	private final DoubleArraySubscriber m_pose = NetworkTableInstance.getDefault()
			.getDoubleArrayTopic("/T265/pose").subscribe(new double[0]);

	private final IntegerSubscriber m_confidence = NetworkTableInstance.getDefault()
			.getIntegerTopic("/T265/confidence").subscribe(0);

	/** Checks if the camera is connected, sending new data, and sure about it. */
	boolean isWorking() {
		long age = RobotController.getFPGATime() - m_pose.getLastChange();
		return m_pose.get().length == 3
				&& m_confidence.get() >= kMinimumConfidence
				&& age < kMaxAgeMicros;
	}

	/** Gets the camera's direction. Positive is left. */
	Rotation2d getYaw() {
		return Rotation2d.fromDegrees(m_pose.get()[2]);
	}
}

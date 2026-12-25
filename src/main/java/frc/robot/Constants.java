// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/**
 * Robot-wide constants.
 *
 * <p>Only put constant values here (public static final), not anything functional.
 */
public final class Constants {

  /** Set to true only after all the IDs and ports below are correct. The robot won't drive before. */
  public static final boolean kIdsAreSet = false;

  /** Name of the CAN bus: "rio" for the roboRIO, or the CANivore's name. */
  public static final String kCanBusName = "rio";

  // ---------- CAN IDs and encoder ports ----------
  // Every CAN ID must be different, and every encoder port must be different.
  // Drive direction: 1.0 is normal, -1.0 reverses the wheel.

  public static final class FrontLeft {
    public static final int kDriveMotorId = 1;
    public static final int kTurningMotorId = 2;
    public static final int kEncoderPort = 0;
    public static final double kEncoderOffsetDegrees = 0.0; // Measure later
    public static final double kDriveDirection = 1.0;
  }

  public static final class FrontRight {
    public static final int kDriveMotorId = 3;
    public static final int kTurningMotorId = 4;
    public static final int kEncoderPort = 1;
    public static final double kEncoderOffsetDegrees = 0.0; // Measure later
    public static final double kDriveDirection = 1.0;
  }

  public static final class BackLeft {
    public static final int kDriveMotorId = 5;
    public static final int kTurningMotorId = 6;
    public static final int kEncoderPort = 2;
    public static final double kEncoderOffsetDegrees = 0.0; // Measure later
    public static final double kDriveDirection = 1.0;
  }

  public static final class BackRight {
    public static final int kDriveMotorId = 7;
    public static final int kTurningMotorId = 8;
    public static final int kEncoderPort = 3;
    public static final double kEncoderOffsetDegrees = 0.0; // Measure later
    public static final double kDriveDirection = 1.0;
  }

  // ---------- Robot measurements ----------

  /** Distance between the front and back wheels, center to center. */
  public static final double kFrontToBackMeters = 0.50;

  /** Distance between the left and right wheels, center to center. */
  public static final double kLeftToRightMeters = 0.50;

  /** Wheel diameter. */
  public static final double kWheelDiameterMeters = 0.1016;

  /** Drive motor rotations for one wheel rotation. */
  public static final double kDriveGearRatio = 6.75;

  // ---------- Speed ----------

  /** Wheel speed at full motor power, in meters per second. */
  public static final double kMaxSpeedMetersPerSecond = 4.0;

  /** Fraction of the maximum speed the driver can use. Keep it low for the first tests. */
  public static final double kDriverSpeedLimit = 0.2;

  // =====================================================================
  //  END OF ROBOT VALUES
  // =====================================================================

  // ---------- Calculated automatically, do not change ----------

  /** Distance the robot moves for each drive motor rotation, in meters. */
  public static final double kDriveMetersPerMotorRotation =
      Math.PI * kWheelDiameterMeters / kDriveGearRatio;

  /** Fastest rotation of the whole robot, in radians per second. */
  public static final double kMaxRotationRadiansPerSecond =
      kMaxSpeedMetersPerSecond / Math.hypot(kFrontToBackMeters / 2, kLeftToRightMeters / 2);

  // ---------- Swerve module PID ----------

  /** Proportional gain for the steering angle (motor output per radian of error). */
  public static final double kPModuleTurningController = 0.5;

  /** Proportional gain for the wheel speed. 0 means there is no speed correction yet. */
  public static final double kPModuleDriveController = 0;

  // ---------- Driver controls ----------

  /** Constants for the driver's controller. */
  public static class OperatorConstants {

    /** USB port of the driver's Xbox controller in the Driver Station. */
    public static final int kDriverControllerPort = 0;

    /** Joystick movement smaller than this is ignored. */
    public static final double kJoystickDeadband = 0.1;
  }
}

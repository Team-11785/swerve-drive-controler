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

  /** Set to true only after all the IDs below are correct. The robot won't drive before. */
  public static final boolean kIdsAreSet = true;

  /** Name of the CAN bus: "rio" for the roboRIO, or the CANivore's name. */
  public static final String kCanBusName = "rio";

  // ---------- CAN IDs ----------
  // Every CAN ID must be different. See the real IDs in Phoenix Tuner X.
  // Drive direction: 1.0 is normal, -1.0 reverses the wheel.

  public static final class FrontLeft {
    public static final int kDriveMotorId = 1; // CHANGE ME
    public static final int kTurningMotorId = 2; // CHANGE ME
    public static final int kEncoderId = 9; // CHANGE ME
    public static final double kEncoderOffsetDegrees = 0.0; // Measure later
    public static final double kDriveDirection = 1.0;
  }

  public static final class FrontRight {
    public static final int kDriveMotorId = 3; // CHANGE ME
    public static final int kTurningMotorId = 4; // CHANGE ME
    public static final int kEncoderId = 10; // CHANGE ME
    public static final double kEncoderOffsetDegrees = 0.0; // Measure later
    public static final double kDriveDirection = 1.0;
  }

  public static final class BackLeft {
    public static final int kDriveMotorId = 5; // CHANGE ME
    public static final int kTurningMotorId = 6; // CHANGE ME
    public static final int kEncoderId = 11; // CHANGE ME
    public static final double kEncoderOffsetDegrees = 0.0; // Measure later
    public static final double kDriveDirection = 1.0;
  }

  public static final class BackRight {
    public static final int kDriveMotorId = 7; // CHANGE ME
    public static final int kTurningMotorId = 8; // CHANGE ME
    public static final int kEncoderId = 12; // CHANGE ME
    public static final double kEncoderOffsetDegrees = 0.0; // Measure later
    public static final double kDriveDirection = 1.0;
  }

  // ---------- Robot measurements ----------

  /** Distance between the front and back wheels, center to center. Average of 58 and 60 cm. */
  public static final double kFrontToBackMeters = 0.59;

  /** Distance between the left and right wheels, center to center. Average of 60 and 61 cm. */
  public static final double kLeftToRightMeters = 0.605;

  /** Wheel diameter. */
  public static final double kWheelDiameterMeters = 0.10;

  /** Drive motor rotations for one wheel rotation. SDS MK5n with the R3 gear. */
  public static final double kDriveGearRatio = 5.27;

  /** Turning motor direction. Change to -1.0 if the wheels spin around without stopping. */
  public static final double kTurningDirection = 1.0;

  // ---------- Speed ----------

  /** Wheel speed at full motor power, in meters per second. Calculated for a Kraken X60. */
  public static final double kMaxSpeedMetersPerSecond = 5.8;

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

  // ---------- Simulation only (no effect on the real robot) ----------

  /** Robot weight with battery and bumpers, in kilograms. */
  public static final double kSimRobotMassKg = 50.0;

  /** Turning motor rotations for one full turn of the module. SDS MK5n. */
  public static final double kSimTurningGearRatio = 287.0 / 11.0;

  // ---------- Swerve module PID ----------

  /**
   * Proportional gain for the steering angle (motor output per radian of error). Too high makes the
   * wheels overshoot and spin without stopping: 0.5 did that in simulation.
   */
  public static final double kPModuleTurningController = 0.25;

  /** Proportional gain for the wheel speed. 0 means there is no speed correction yet. */
  public static final double kPModuleDriveController = 0;

  // ---------- Turning the whole robot ----------

  /** Turning speed (radians per second) for each radian away from the target direction. */
  public static final double kPHeading = 4.0;

  /** The robot stops turning when it is this close to the target direction. */
  public static final double kHeadingToleranceDegrees = 1.5;

  // ---------- Driver controls ----------

  /** Constants for the driver's controller. */
  public static class OperatorConstants {

    /** USB port of the driver's Xbox controller in the Driver Station. */
    public static final int kDriverControllerPort = 0;

    /** Joystick movement smaller than this is ignored. */
    public static final double kJoystickDeadband = 0.1;

    /** How far to push the right stick before the robot follows its direction (0 to 1). */
    public static final double kHeadingStickThreshold = 0.5;
  }
}

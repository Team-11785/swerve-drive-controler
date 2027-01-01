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

  /**
   * The "Safety" switch on the dashboard: while it is on, the robot can't drive. This is its position
   * every time the real robot starts. Turn it off on the dashboard only after all the IDs below are
   * correct. In simulation it starts off.
   */
  public static final boolean kSafetyOnAtStart = true;

  /** Name of the CAN bus: "rio" for the roboRIO, or the CANivore's name. */
  public static final String kCanBusName = "rio";

  // ---------- CAN IDs ----------
  // Order: front left, back right, front right, back left.
  // Drive motors are 0-3, turning motors are 4-7, encoders are 0-3.
  // Drive and turning motors are the same type (TalonFX), so they can't share IDs.
  // Set the same IDs on the real devices in Phoenix Tuner X.
  // Drive direction: 1.0 is normal, -1.0 reverses the wheel.

  public static final class FrontLeft {
    public static final int kDriveMotorId = 0;
    public static final int kTurningMotorId = 4;
    public static final int kEncoderId = 2; // "CANCoder front left"
    public static final double kEncoderOffsetDegrees = 0.0; // Measure later
    public static final double kDriveDirection = 1.0;
  }

  public static final class FrontRight {
    public static final int kDriveMotorId = 2;
    public static final int kTurningMotorId = 6;
    public static final int kEncoderId = 0; // "CANCoder front right"
    public static final double kEncoderOffsetDegrees = 0.0; // Measure later
    public static final double kDriveDirection = 1.0;
  }

  public static final class BackLeft {
    public static final int kDriveMotorId = 3;
    public static final int kTurningMotorId = 7;
    public static final int kEncoderId = 1; // "CANCoder back left"
    public static final double kEncoderOffsetDegrees = 0.0; // Measure later
    public static final double kDriveDirection = 1.0;
  }

  public static final class BackRight {
    public static final int kDriveMotorId = 1;
    public static final int kTurningMotorId = 5;
    public static final int kEncoderId = 3; // "CANCoder back right"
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

  /** How fast the driver can turn the robot, in degrees per second. */
  public static final double kDriverTurnDegreesPerSecond = 30.0;

  /** How gently a turn starts: degrees per second added every second. Lower is smoother. */
  public static final double kDriverTurnAcceleration = 60.0;

  /**
   * How much of the turning motors' power may be used to steer the wheels, from 0 to 1. 0.15 steers
   * about 300 degrees per second. A Kraken X44 at full power can do about 1800.
   */
  public static final double kSteeringPowerLimit = 0.15;

  /** Slow mode (left trigger): fraction of the normal driving and turning speed. */
  public static final double kSlowModeSpeed = 0.4;

  /** How fast the driver can speed up or brake, in meters per second, every second. */
  public static final double kMaxAcceleration = 6.0;

  // =====================================================================
  //  END OF ROBOT VALUES
  // =====================================================================

  // ---------- Current limits, in amps ----------
  // They protect the motors and stop the battery voltage from dropping too low.
  // Motor: how hard it can push. Battery: how much it can take from the battery.

  public static final double kDriveMotorCurrentLimit = 60.0;
  public static final double kDriveBatteryCurrentLimit = 40.0;
  public static final double kTurningMotorCurrentLimit = 40.0;
  public static final double kTurningBatteryCurrentLimit = 20.0;

  // ---------- Calculated automatically, do not change ----------

  /** Distance the robot moves for each drive motor rotation, in meters. */
  public static final double kDriveMetersPerMotorRotation =
      Math.PI * kWheelDiameterMeters / kDriveGearRatio;

  // ---------- Simulation only (no effect on the real robot) ----------

  /**
   * Robot weight with battery, without bumpers, in kilograms. Added up from the parts: modules with
   * motors 10.7, battery 5.9, PDP 0.6, roboRIO 0.3. Guesses: frame 2.5, wires and small parts 2.
   * Replace it after weighing the robot.
   */
  public static final double kSimRobotMassKg = 22.0;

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

  /**
   * What the right stick does. True: the robot faces where the stick points. False: pushing the
   * stick sideways turns the robot, and it holds its direction when the stick is released.
   */
  public static final boolean kRightStickPointsDirection = true;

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
    public static final double kHeadingStickThreshold = 0.7;

    /** Right stick movement smaller than this, in degrees, is ignored: a thumb is never steady. */
    public static final double kHeadingStickWobbleDegrees = 6.0;
  }
}

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {

  public static final double kPModuleTurningController = 0.5;
  public static final double kPModuleDriveController = 0;

  public static final double kMaxSpeedMetersPerSecond = 4.0;
  // TODO: 'EncoderDistancePerPulse' should be calculated based on the gearing and wheel diameter
  public static final double kDriveEncoderDistancePerPulse = 0.0011265396; 

  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }
}

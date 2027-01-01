// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.DriveWithJoysticks;
import frc.robot.subsystems.Drivetrain;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

/** Creates the robot's subsystems and connects them to the driver's controller. */
public class RobotContainer {

  // ---------- Subsystems ----------

  private final Drivetrain m_drivetrain = new Drivetrain();

  // ---------- Controllers ----------

  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  /** Sets up the controls. */
  public RobotContainer() {
    configureBindings();

    // Text box for notes on the dashboard. The robot remembers the text after a restart
    SmartDashboard.setDefaultString("Notes", "");
    SmartDashboard.setPersistent("Notes");
  }

  /** Connects buttons and joysticks to commands. */
  private void configureBindings() {
    // Sticks and left trigger. Runs whenever no other command is using the drivetrain
    m_drivetrain.setDefaultCommand(new DriveWithJoysticks(m_drivetrain, m_driverController));

    // Start: the direction the robot faces now becomes "away from the driver"
    m_driverController.start().onTrue(
        m_drivetrain.runOnce(m_drivetrain::resetHeading).ignoringDisable(true));

    // Hold X: turn the wheels into an X, so the robot is hard to push
    m_driverController.x().whileTrue(m_drivetrain.run(m_drivetrain::lockWheels));

    // Hold B: turn all the wheels to 0, straight forward
    m_driverController.b().whileTrue(m_drivetrain.run(m_drivetrain::pointWheelsForward));

    // Y: turn Safety on or off, same as the switch on the dashboard
    m_driverController.y().onTrue(
        m_drivetrain.runOnce(m_drivetrain::toggleSafety).ignoringDisable(true));
  }

  /**
   * Gets the command to run in autonomous.
   *
   * @return the autonomous command
   */
  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command yet");
  }
}

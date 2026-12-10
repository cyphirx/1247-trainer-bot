// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends TimedRobot {
  private RobotContainer m_robotContainer;

  // Runs once when the robot code starts. All the robot's parts and controls are set up in RobotContainer.
  @Override
  public void robotInit() {
    m_robotContainer = new RobotContainer();
  }

  // Runs every loop (50 times a second) in every mode, even when the robot is disabled.
  @Override
  public void robotPeriodic() {
    SmartDashboard.putString("Running Commands", m_robotContainer.runningCommands.toString());

    // The scheduler is what makes the robot work: it checks the buttons, starts and stops commands, and calls
    // every subsystem's periodic(). Without this line, nothing would drive.
    CommandScheduler.getInstance().run();
  }

  @Override
  public void testInit() {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }
}

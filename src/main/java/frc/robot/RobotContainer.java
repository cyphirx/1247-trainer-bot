// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.ArrayList;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.OIConstants;
import frc.robot.subsystems.SwerveDrivetrain;
import frc.robot.utils.SimulatedBattery;

/**
 * Declares the robot's subsystems and maps the driver controls onto them.
 * The robot is currently just a swerve drive base driven robot-relative (no field-oriented driving).
 */
public class RobotContainer {
  public static final SimulatedBattery GLOBAL_SIMULATED_BATTERY = new SimulatedBattery();

  /** The two input devices the driver can choose between on the dashboard. */
  private enum InputMode { JOYSTICK, XBOX }

  private final SwerveDrivetrain m_robotDrive = new SwerveDrivetrain();

  // Both objects read the same USB port. Only one real device is plugged in, and the dashboard chooser
  // tells the code which one to listen to. (A joystick and an Xbox controller number their axes
  // and buttons differently, which is why we need both.)
  private final CommandJoystick m_driverJoystick = new CommandJoystick(OIConstants.kDriverControllerPort);
  private final CommandXboxController m_driverXbox = new CommandXboxController(OIConstants.kDriverControllerPort);

  private final SendableChooser<InputMode> m_inputChooser = new SendableChooser<>();

  public ArrayList<String> runningCommands = new ArrayList<String>();

  public RobotContainer() {
    // Keeps a list of the commands that are running, shown on the dashboard by Robot.java for debugging.
    CommandScheduler.getInstance().onCommandInitialize(t -> runningCommands.add(t.getName()));
    CommandScheduler.getInstance().onCommandFinish(t -> runningCommands.remove(t.getName()));

    m_inputChooser.setDefaultOption("Joystick", InputMode.JOYSTICK);
    m_inputChooser.addOption("Xbox Controller", InputMode.XBOX);
    SmartDashboard.putData("Driver Input", m_inputChooser);

    configureButtonBindings();

    // A default command runs whenever nothing else is using the drivetrain, which here means always.
    // The () -> ... pieces are small functions that are run every loop, so we read the CURRENT stick
    // positions each time (not just once at startup). The chooser is checked the same way, so the device
    // can be changed live from the dashboard.
    m_robotDrive.setDefaultCommand(m_robotDrive.defaultControllerCommand(
      () -> isXbox() ? m_driverXbox.getRightY() : m_driverJoystick.getY(),      // forward / backward
      () -> isXbox() ? m_driverXbox.getRightX() : m_driverJoystick.getX(),      // strafe
      () -> isXbox() ? m_driverXbox.getLeftX()  : m_driverJoystick.getTwist()   // rotate
    ));
  }

  // True if the driver picked the Xbox controller on the dashboard.
  private boolean isXbox() {
    return m_inputChooser.getSelected() == InputMode.XBOX;
  }

  private void configureButtonBindings() {
    // Hold to lock the wheels in an X formation so the robot resists being pushed.
    // Joystick: button 20. Xbox: X button. Each is gated on the selected device because both
    // objects read the same port.
    m_driverJoystick.button(20).and(() -> !isXbox())
      .whileTrue(new RunCommand(m_robotDrive::setX, m_robotDrive));
    m_driverXbox.x().and(this::isXbox)
      .whileTrue(new RunCommand(m_robotDrive::setX, m_robotDrive));
  }
}

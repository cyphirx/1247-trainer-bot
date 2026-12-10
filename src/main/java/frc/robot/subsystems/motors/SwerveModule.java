// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.motors;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkSim;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Configs;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.Constants.DriveConstants;

/**
 * One swerve module: a wheel that can both roll (drive motor) and point in any direction (turning motor).
 * The drivetrain gives each module a target speed and angle and the module makes the wheel do it.
 */
public class SwerveModule {
  /**
   * The settings that make one module different from the others. They are kept together in Constants.java.
   * A "record" is just a small class that holds values.
   */
  public static record SwerveModuleConfig(int driveCanId, int pivotCanId, Angle zeroOffset, boolean invertDrive) {}
  
  private final SparkMax m_driveMotor;
  private final SparkMax m_turnMotor;

  // The drive encoder is built into the NEO and counts motor rotation (relative: it starts at 0 on boot).
  // The turning encoder is a separate sensor on the module that always knows the wheel angle (absolute).
  private final RelativeEncoder m_driveEncoder;
  private final SparkAbsoluteEncoder m_turnEncoder;

  // A closed-loop controller runs on the Spark MAX itself: we give it a target (speed or angle) and
  // it adjusts the motor power many times a second to reach it. The PID numbers are in Configs.java.
  private final SparkClosedLoopController m_driveClosedLoopController;
  private final SparkClosedLoopController m_turnClosedLoopController;
  
  private SwerveModuleState m_desiredState = new SwerveModuleState(0.0, new Rotation2d());

  // Only used when running the robot code in the simulator on a computer; null on the real robot.
  private SparkSim m_driveMotorSim;
  private SparkSim m_turnMotorSim;
  
  /**
   * Constructs a SwerveModule.
   *
   * @param driveMotorChannel The CAN ID of the drive motor.
   * @param turningMotorChannel The CAN ID of the turning motor.
   * @param chassisAngularOffset Turning-encoder reading (in rotations) when the wheel points straight ahead.
   * @param invertDrive True if the drive motor must be reversed so positive speed rolls the wheel forward.
   */
  @SuppressWarnings("resource") // its probably fine
  public SwerveModule(
      int driveMotorChannel,
      int turningMotorChannel,
      double chassisAngularOffset,
      boolean invertDrive
    ) {
    m_driveMotor = new SparkMax(driveMotorChannel, MotorType.kBrushless);
    m_turnMotor = new SparkMax(turningMotorChannel, MotorType.kBrushless);

    // Creates the dashboard entries at 0 so they exist before the first drive command; they are
    // updated every loop in setDesiredState(). Handy for comparing target vs. actual wheel speed and angle.
    SmartDashboard.setDefaultNumber("Drive Motor " + driveMotorChannel + " Target Velocity", 0);
    SmartDashboard.setDefaultNumber("Drive Motor " + driveMotorChannel + " Velocity", 0);
    SmartDashboard.setDefaultNumber("Turning Motor " + turningMotorChannel + " Target Theta", 0);
    SmartDashboard.setDefaultNumber("Turning Motor " + turningMotorChannel + " Theta", 0);

    m_driveEncoder = m_driveMotor.getEncoder();
    m_turnEncoder = m_turnMotor.getAbsoluteEncoder();

    m_driveClosedLoopController = m_driveMotor.getClosedLoopController();
    m_turnClosedLoopController = m_turnMotor.getClosedLoopController();

    // The config object is shared by all four modules, so each module sets its own values and applies
    // them immediately below (before the next module is built).
    SparkMaxConfig driveConfig = Configs.SwerveModule.drivingConfig;
    driveConfig.inverted(invertDrive);

    SparkMaxConfig turningConfig = Configs.SwerveModule.turningConfig;
    turningConfig.absoluteEncoder.zeroOffset(chassisAngularOffset);

    // Send the settings to the Spark MAX. kPersistParameters saves them in the controller's memory too.
    m_driveMotor.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    m_turnMotor.configure(turningConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // Start by "wanting" to point wherever the wheel already points, so nothing snaps when the robot is enabled.
    m_desiredState.angle = new Rotation2d(m_turnEncoder.getPosition());

    // Simulation only: fake motors, plus a pretend battery that sags when the motors draw current.
    if (Robot.isSimulation()) {
      m_driveMotorSim = new SparkSim(m_driveMotor, DCMotor.getNEO(1));
      m_turnMotorSim = new SparkSim(m_turnMotor, DCMotor.getNEO(1));
      RobotContainer.GLOBAL_SIMULATED_BATTERY.registerPowerDrain(this::getSimulatedDrivePowerDrain);
      RobotContainer.GLOBAL_SIMULATED_BATTERY.registerPowerDrain(this::getSimulatedTurnPowerDrain);
    }

  }

  public double getSimulatedDrivePowerDrain() {
    return m_driveMotorSim.getMotorCurrent();
  }

  public double getSimulatedTurnPowerDrain() {
    return m_turnMotorSim.getMotorCurrent();
  }

  /** Convenience constructor: builds a module from one config from Constants.java. */
  public SwerveModule(SwerveModuleConfig config) {
    this(config.driveCanId, config.pivotCanId, config.zeroOffset.in(Rotations), config.invertDrive);
  }

  /**
   * Returns the current state of the module.
   *
   * @return The current state of the module.
   */
  public SwerveModuleState getState() {
    return new SwerveModuleState(
      getDriveMotorVelocity(),
      getTurnMotorRotation2d()
    );
  }

  /**
   * Returns the current position of the module.
   *
   * @return The current position of the module.
   */
  public SwerveModulePosition getPosition() {
    // NOTE: the angle is negated here but not in getState(). This is inherited from the original code and the
    // reason is not documented. It only affects the odometry (the Field display), not how the wheels drive.
    // Ask a mentor before changing it.
    return new SwerveModulePosition(
      getDriveMotorPosition(),
      getTurnMotorRotation2d().unaryMinus()
    );
  }

  // The three getters below read from the fake motors in simulation and the real encoders on the robot.
  private Rotation2d getTurnMotorRotation2d() {
    if (Robot.isSimulation()) {
      return new Rotation2d(m_turnMotorSim.getPosition());
    }
    return new Rotation2d(m_turnEncoder.getPosition());
  }

  private double getDriveMotorVelocity() {
    if (Robot.isSimulation()) {
      return m_driveMotorSim.getVelocity();
    }
    return m_driveEncoder.getVelocity();
  }

  private double getDriveMotorPosition() {
    if (Robot.isSimulation()) {
      return m_driveMotorSim.getPosition();
    }
    return m_driveEncoder.getPosition();
  }

  /**
   * Tells the module what the wheel should do. Called every loop (50 times a second) by the drivetrain.
   *
   * @param desiredState Desired state with speed (meters per second) and angle.
   */
  public void setDesiredState(SwerveModuleState desiredState) {
    SwerveModuleState correctedDesiredState = desiredState;
    Rotation2d currentRotation = getTurnMotorRotation2d();

    // optimize(): if the wheel would have to turn more than 90 degrees, turn the shorter way and roll
    // backwards instead. The wheel then never needs to spin more than a quarter turn.
    // cosineScale(): slow the wheel down while it is still pointing the wrong way, so the robot doesn't
    // lurch sideways while the wheel is still swinging around to its target angle.
    // (Both change the state object in place, so the dashboard values below are the adjusted ones.)
    correctedDesiredState.optimize(currentRotation);
    correctedDesiredState.cosineScale(currentRotation);

    SmartDashboard.putNumber("Drive Motor " + m_driveMotor.getDeviceId() + " Target Velocity", desiredState.speedMetersPerSecond);
    SmartDashboard.putNumber("Drive Motor " + m_driveMotor.getDeviceId() + " Velocity", getDriveMotorVelocity());
    SmartDashboard.putNumber("Turning Motor " + m_turnMotor.getDeviceId() + " Target Theta", desiredState.angle.getDegrees());
    SmartDashboard.putNumber("Turning Motor " + m_turnMotor.getDeviceId() + " Theta", getTurnMotorRotation2d().getDegrees());

    if (Robot.isSimulation()) {
      m_driveMotorSim.iterate(desiredState.speedMetersPerSecond, RobotContainer.GLOBAL_SIMULATED_BATTERY.getVoltage().in(Volts), DriveConstants.kDrivePeriod.in(Seconds));
      m_turnMotorSim.setPosition(desiredState.angle.getRadians());
      return;
    }

    // Limit the speed to +/- the robot's max speed, then hand the targets to the Spark MAX control loops.
    m_driveClosedLoopController.setSetpoint(
      Math.max(
        Math.min(
          correctedDesiredState.speedMetersPerSecond,
          DriveConstants.kMaxSpeed.in(MetersPerSecond)
        ),
        -DriveConstants.kMaxSpeed.in(MetersPerSecond)
      ), ControlType.kVelocity);
    m_turnClosedLoopController.setSetpoint(correctedDesiredState.angle.getRadians(), ControlType.kPosition);

    m_desiredState = desiredState;
  }

  /** Sets the drive encoder's distance back to 0 (the wheel angle is not affected). */
  public void resetEncoder() {
    if (Robot.isSimulation()) {
      m_driveMotorSim.setPosition(0);
      return;
    }
    m_driveEncoder.setPosition(0);
  }
}

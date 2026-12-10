// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Seconds;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.GyroConstants;
import frc.robot.subsystems.motors.SwerveModule;
import frc.robot.utils.DriveInput;

/**
 * The whole drive base: four swerve modules plus the gyro.
 *
 * <p>All driving is robot-relative: "forward" means the front of the robot, however it is rotated.
 * As a SubsystemBase, only one command at a time can control it, and its periodic() method
 * runs automatically every 20 ms.
 */
public class SwerveDrivetrain extends SubsystemBase {

  private final SwerveModule m_frontLeft = new SwerveModule(DriveConstants.frontLeftConfig);
  private final SwerveModule m_rearLeft = new SwerveModule(DriveConstants.rearLeftConfig);
  private final SwerveModule m_frontRight = new SwerveModule(DriveConstants.frontRightConfig);
  private final SwerveModule m_rearRight = new SwerveModule(DriveConstants.rearRightConfig);

  // The gyro measures which way the robot is facing. Odometry uses it to tell turning apart from driving.
  private final Pigeon2 m_gyro = new Pigeon2(GyroConstants.kPigeonPort);

  private final Field2d m_field = new Field2d();

  // Odometry estimates where the robot is on the field by adding up wheel movement and gyro heading.
  // It starts at (0, 0) facing forward whenever the code starts, and slowly drifts. It is only used for the
  // dashboard Field display, not for driving.
  private final SwerveDriveOdometry m_odometry =
      new SwerveDriveOdometry(
          DriveConstants.kDriveKinematics,
          m_gyro.getRotation2d(),
          getModulePositions(),
          Pose2d.kZero);

  // How far each wheel has rolled and which way it points. The ORDER (FL, FR, RL, RR) must match the one in
  // DriveConstants.kDriveKinematics that the odometry was built with.
  private SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
      m_frontLeft.getPosition(),
      m_frontRight.getPosition(),
      m_rearLeft.getPosition(),
      m_rearRight.getPosition()
    };
  }

  public SwerveDrivetrain() {
    // Adds the Field display to the dashboard once. periodic() below only moves the robot on it.
    SmartDashboard.putData("Field", m_field);
  }

  // Runs automatically every loop (about 50 times a second).
  @Override
  public void periodic() {
    m_odometry.update(m_gyro.getRotation2d(), getModulePositions());
    m_field.setRobotPose(getPose());
    SmartDashboard.putString("Angle", m_gyro.getRotation2d().toString());
  }

  /** Returns the currently-estimated pose of the robot. */
  public Pose2d getPose() {
    return m_odometry.getPoseMeters();
  }

  /**
   * Drives the robot relative to itself. Call this every loop (the default command does). Each call
   * sets new targets for the wheels, and the motor controllers keep chasing the last targets they were
   * given, so to stop, call it with zeros rather than just not calling it.
   *
   * @param xSpeed Speed in the x direction (forward).
   * @param ySpeed Speed in the y direction (sideways).
   * @param rot Angular rate of the robot.
   */
  public void drive(double xSpeed, double ySpeed, double rot) {
    drive(new ChassisSpeeds(xSpeed, ySpeed, rot));
  }

  public void drive(ChassisSpeeds speeds) {
    // discretize(): the robot keeps moving during the 20 ms between loops, so this slightly adjusts the
    // request to stop it drifting off-course when driving and turning at the same time.
    // toSwerveModuleStates(): the kinematics math that turns "robot speed" into a speed + angle for each wheel.
    var swerveModuleStates = DriveConstants
      .kDriveKinematics
      .toSwerveModuleStates(
        ChassisSpeeds.discretize(speeds, DriveConstants.kDrivePeriod.in(Seconds))
      );
    setModuleStates(swerveModuleStates);
    // The simulated gyro has no real motion to read, so in simulation we turn it by hand to match.
    if (RobotBase.isSimulation()) {
      m_gyro.getSimState().addYaw(speeds.omegaRadiansPerSecond);
    }
  }

  /**
   * Drives robot-relative from raw (unfiltered) axis suppliers. Forward and strafe are stick-style
   * inputs (up = negative); deadband and scaling are applied here (see DriveInput).
   */
  public Command defaultControllerCommand(DoubleSupplier forward, DoubleSupplier strafe, DoubleSupplier rotation) {
    return new RunCommand(() -> this.drive(
      DriveInput.applyForwardFilter(forward),
      DriveInput.applyStrafeFilter(strafe),
      DriveInput.applyRotationFilter(rotation)
    ), this);
  }

  /** Points the wheels in an X shape so the robot resists being pushed. Speed is 0, so it doesn't drive. */
  public void setX() {
    m_frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
  }

  /** Sets the swerve module states. */
  public void setModuleStates(SwerveModuleState[] desiredStates) {
    // desaturate: if driving and turning at once asks one wheel to go faster than the max speed, slow ALL
    // the wheels down by the same proportion so the robot still moves in the direction requested.
    SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, DriveConstants.kMaxSpeed);
    // NOTE: the order here is intentionally swapped relative to DriveConstants.kDriveKinematics
    // (front/back). This is inherited from the original robot code; verify on the robot before changing.
    m_frontLeft.setDesiredState(desiredStates[2]);
    m_frontRight.setDesiredState(desiredStates[3]);
    m_rearLeft.setDesiredState(desiredStates[0]);
    m_rearRight.setDesiredState(desiredStates[1]);
  }
}

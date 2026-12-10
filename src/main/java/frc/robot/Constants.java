// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Seconds;


import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.TimedRobot;
import frc.robot.subsystems.motors.SwerveModule.SwerveModuleConfig;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  /** Everything about the drive base: wiring, wheel alignment, robot size and speed limits. */
  public static final class DriveConstants {
    // Whether each drive motor must be reversed so that a positive command rolls the wheel forward.
    // This depends on how each module was built, so re-check it after rebuilding a module.
    public static final boolean kFrontLeftDriveInverted  = true;
    public static final boolean kFrontRightDriveInverted = true;
    public static final boolean kBackLeftDriveInverted   = true;
    public static final boolean kBackRightDriveInverted  = true;

    // The turning-encoder reading (in rotations, 0 to 1) when a wheel points straight ahead.
    // If a module is rebuilt or its encoder is replaced these must be measured again, or that
    // wheel will point the wrong way. A wheel that is off by a constant angle usually means a bad offset.
    public static final Angle kFrontLeftChassisAngularOffset  = Rotations.of(0.7006581);
    public static final Angle kFrontRightChassisAngularOffset = Rotations.of(0.4643519);
    public static final Angle kBackLeftChassisAngularOffset   = Rotations.of(0.2181360);
    public static final Angle kBackRightChassisAngularOffset  = Rotations.of(0.1978697);

    //#region CAN Ids
    // Each Spark MAX has its own CAN ID, set in the REV Hardware Client. These must match the robot.
    public static final int kFrontLeftDriveMotorPort  = 5;
    public static final int kFrontRightDriveMotorPort = 3;
    public static final int kBackLeftDriveMotorPort   = 7;
    public static final int kBackRightDriveMotorPort  = 1;

    public static final int kFrontLeftTurningMotorPort  = 6;
    public static final int kFrontRightTurningMotorPort = 4;
    public static final int kBackLeftTurningMotorPort   = 8;
    public static final int kBackRightTurningMotorPort  = 2;
    //#endregion

    //#region Module configs
    public static final SwerveModuleConfig frontLeftConfig = new SwerveModuleConfig(
        kFrontLeftDriveMotorPort,
        kFrontLeftTurningMotorPort,
        kFrontLeftChassisAngularOffset,
        kFrontLeftDriveInverted
      );

    public static final SwerveModuleConfig frontRightConfig = new SwerveModuleConfig(
        kFrontRightDriveMotorPort,
        kFrontRightTurningMotorPort,
        kFrontRightChassisAngularOffset,
        kFrontRightDriveInverted
      );

    public static final SwerveModuleConfig rearLeftConfig = new SwerveModuleConfig(
        kBackLeftDriveMotorPort,
        kBackLeftTurningMotorPort,
        kBackLeftChassisAngularOffset,
        kBackLeftDriveInverted
      );

    public static final SwerveModuleConfig rearRightConfig = new SwerveModuleConfig(
        kBackRightDriveMotorPort,
        kBackRightTurningMotorPort,
        kBackRightChassisAngularOffset,
        kBackRightDriveInverted
      );
    //#endregion


    // How long one robot loop lasts (0.02 seconds, i.e. 50 times a second). The drivetrain uses it to
    // correct for the robot still moving while a loop runs (see ChassisSpeeds.discretize).
    public static final Time kDrivePeriod = Seconds.of(TimedRobot.kDefaultPeriod);

    // Measured between the CENTERS of the wheels. If these are wrong, the robot will rotate at the wrong
    // rate and drift sideways while turning.
    public static final Distance kTrackWidth = Inches.of(24.5); // left wheels to right wheels
    public static final Distance kWheelBase  = Inches.of(18.5); // front wheels to back wheels

    // Where each wheel sits relative to the center of the robot (+x = toward the front, +y = toward the left).
    // The ORDER matters: it is front left, front right, rear left, rear right, and WPILib returns the
    // calculated wheel states in this same order (see SwerveDrivetrain.setModuleStates).
    public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
        new Translation2d(kWheelBase.div(2), kTrackWidth.div(2)),
        new Translation2d(kWheelBase.div(2), kTrackWidth.div(2).unaryMinus()),
        new Translation2d(kWheelBase.div(2).unaryMinus(), kTrackWidth.div(2)),
        new Translation2d(kWheelBase.div(2).unaryMinus(), kTrackWidth.div(2).unaryMinus())
      );

    // Top speed a driver can command. A full stick push asks for exactly this, and no wheel is
    // ever told to go faster. Lower it for new drivers.
    public static final LinearVelocity kMaxSpeed = MetersPerSecond.of(4.8);
    // Fastest the robot may spin. 2 * pi radians per second is one full turn per second, so 1.5 * pi is
    // three quarters of a turn per second. Lowered from a full turn because that was too twitchy for new drivers.
    public static final AngularVelocity kMaxAngularSpeed = RadiansPerSecond.of(1.5 * Math.PI);
  }

  /** The gyro (Pigeon 2) reports which way the robot is facing. */
  public static final class GyroConstants {
    /** Pigeon 2 CAN ID. */
    public static final int kPigeonPort = 10;
  }

  /** Facts about a single swerve module (wheel size and gearing) used to convert motor turns into real distances. */
  public static final class ModuleConstants {
    public static final Distance kWheelDiameter = Meters.of(0.0762); // 3 inches
    public static final Distance kWheelCircumference = kWheelDiameter.times(Math.PI);

    public static final int kDrivingMotorPinionTeeth = 14;
    // How many times the drive motor turns for ONE turn of the wheel, worked out from the tooth counts of each
    // gear stage. The formula was copied from an SDS MK4 L3 reference; the team has checked that it matches our modules.
    public static final double kDrivingMotorReduction = (45.0 * 16.0 * 50.0) / (kDrivingMotorPinionTeeth * 15.0 * 28.0);
    // Theoretical wheel speed with nothing slowing it down. Configs.java uses it to guess how many volts a given speed needs.
    public static final AngularVelocity kDriveWheelFreeSpeed = RPM.of((NeoMotorConstants.kNeoFreeSpeed.times(kWheelCircumference).magnitude()) / kDrivingMotorReduction);

    // Conversion factors let the Spark MAX report distance in METERS and speed in meters per second,
    // instead of motor rotations. Meters traveled per motor rotation = wheel circumference / gear reduction.
    public static final double kDriveFactor = ModuleConstants.kWheelDiameter.abs(Meters) * Math.PI / ModuleConstants.kDrivingMotorReduction;
    // The turning encoder counts in rotations; one rotation is 2 * pi radians, which is what WPILib angles use.
    public static final double kTurnFactor  = 2 * Math.PI;

    // Resistance to speeding up or slowing down. Currently not used anywhere in the code.
    public static final double kDriveMomentOfInertia = 0.025;
    public static final double kTurnMomentOfInertia  = 0.004;
  }

  /** Operator interface: settings for the driver's controls. */
  public static final class OIConstants {
    // The USB port number in the Driver Station that the joystick or Xbox controller must be on.
    public static final int kDriverControllerPort = 0;

    // Stick values this close to zero (on a scale of 0 to 1) are treated as zero. Sticks never rest at
    // exactly zero, and without this the robot would slowly creep when nobody is touching it.
    // This one is used for forward/back and sideways.
    public static final double kDriveDeadband = 0.03;

    // Same idea, but only for rotating. It is bigger because a joystick's twist axis is noisy and a light touch
    // on it should not spin the robot. If the robot still turns on its own, raise it. If turning feels
    // sluggish to start, lower it.
    public static final double kRotationDeadband = 0.10;
  }

  /** Published specs for the REV motors. */
  public static final class NeoMotorConstants {
    // Top speed of a NEO with no load, from REV's spec sheet.
    public static final AngularVelocity kNeoFreeSpeed = RPM.of(5676);
    // Not used: we have no Vortex motors anymore.
    public static final AngularVelocity kVortexFreeSpeedRpm = RPM.of(6784);
  }
}

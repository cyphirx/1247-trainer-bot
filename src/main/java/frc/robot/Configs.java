package frc.robot;
import static edu.wpi.first.units.Units.RPM;

import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants.ModuleConstants;

/**
 * Settings that are written to the Spark MAX motor controllers when the robot code starts.
 * Changing a number here changes how every wheel behaves, so test on blocks afterwards.
 */
public final class Configs {
  public static final class SwerveModule {
    // One config is shared by all four modules. SwerveModule fills in the per-module parts (drive
    // direction and encoder offset) and sends it to its motor right away, before the next module does.
    public static final SparkMaxConfig turningConfig = new SparkMaxConfig();
    public static final SparkMaxConfig drivingConfig = new SparkMaxConfig();

    static {
      // Feed-forward is a good first guess at how much voltage a speed needs, so the PID loop only has
      // to correct small mistakes. A full battery is about 12 volts, so this is volts per RPM.
      double nominalVoltage = 12;
      double drivingVelocityFeedForward = nominalVoltage / ModuleConstants.kDriveWheelFreeSpeed.in(RPM);

      drivingConfig
        // Brake: the motor resists turning when stopped, so the robot doesn't coast and is easier to control.
        .idleMode(IdleMode.kBrake)
        // The Spark MAX cuts power above this many amps to protect the motor and the battery.
        .smartCurrentLimit(50);

      // Report distance in meters and speed in meters per second (see ModuleConstants). The velocity
      // factor divides by 60 because the Spark MAX measures speed per MINUTE and we want per SECOND.
      drivingConfig.encoder
        .positionConversionFactor(ModuleConstants.kDriveFactor)
        .velocityConversionFactor(ModuleConstants.kDriveFactor / 60.0);

      // The drive motor runs a speed control loop. P (0.04) pushes harder the further the wheel is from its
      // target speed: higher reacts faster but can oscillate. I and D are not used (0).
      // The 'x 6' scales the feed-forward guess. It was inherited from the original tuning and the reason isn't
      // written down; if the real wheel speed doesn't match the commanded speed, look here first.
      drivingConfig.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(0.04, 0.0, 0)
        .outputRange(-1, 1)
        .feedForward.kV(drivingVelocityFeedForward * 6);

      turningConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(20); // lower than the drive motor; steering needs less power

      // The turning motor uses the absolute encoder, which always knows the wheel's angle, even right
      // after the robot boots. Inverted makes it count in the same direction the wheel steers, otherwise
      // the control loop would push the wrong way and the wheel would spin away from its target.
      turningConfig.absoluteEncoder
        .inverted(true)
        .positionConversionFactor(ModuleConstants.kTurnFactor)
        .velocityConversionFactor(ModuleConstants.kTurnFactor / 60.0)
        .averageDepth(128) // averages many readings so a noisy encoder doesn't make the wheel twitch
        // Pulse-width range of the encoder signal. Left at 0 like the original robot; only change if
        // the encoder is replaced with a different model.
        .startPulseUs(0)
        .endPulseUs(0);

      // The turning motor runs a position control loop. The error is measured in radians, so even a small
      // angle error needs a large output (P = 0.9) to move the wheel quickly.
      turningConfig.closedLoop
        .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
        .pid(0.9, 0, 0)
        .outputRange(-1, 1)
        // Wrapping treats 0 and 2 * pi as the same angle, so the wheel takes the short way around
        // instead of unwinding a whole turn.
        .positionWrappingEnabled(true)
        .positionWrappingInputRange(0, ModuleConstants.kTurnFactor);
    }
  }
}

package frc.robot.utils;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OIConstants;

/**
 * Turns raw stick values (-1 to 1) into real robot speeds.
 *
 * <p>Each filter ignores tiny stick values (the deadband) and scales the rest up to the robot's maximum
 * speed. The three of them differ only in the direction (sign) and which maximum they use.
 */
public class DriveInput {
  // Sticks report "up" as a negative number, so the leading minus flips it so pushing forward drives forward.
  public static double applyForwardFilter(double controllerInput) {
      return -MathUtil.applyDeadband(controllerInput, OIConstants.kDriveDeadband) * DriveConstants.kMaxSpeed.in(MetersPerSecond);
  }

  // The DoubleSupplier versions below let you pass a method such as joystick::getY. A supplier is read
  // each time getAsDouble() is called, so the CURRENT stick value is used every loop.
  public static double applyForwardFilter(DoubleSupplier controllerInput) {
    return applyForwardFilter(controllerInput.getAsDouble());
  }

  // No minus here. This sign convention is inherited from the original robot and has not been
  // re-verified; see the Troubleshooting section of the README if strafing feels backwards.
  public static double applyStrafeFilter(double controllerInput) {
    return MathUtil.applyDeadband(controllerInput, OIConstants.kDriveDeadband) * DriveConstants.kMaxSpeed.in(MetersPerSecond);
  }

  public static double applyStrafeFilter(DoubleSupplier controllerInput) {
    return applyStrafeFilter(controllerInput.getAsDouble());
  }

  // Output is in radians per second, not meters per second. Uses its own, larger deadband (see OIConstants).
  public static double applyRotationFilter(double controllerInput) {
    return -MathUtil.applyDeadband(controllerInput, OIConstants.kRotationDeadband) * DriveConstants.kMaxAngularSpeed.in(RadiansPerSecond);
  }

  public static double applyRotationFilter(DoubleSupplier supplier) {
    return applyRotationFilter(supplier.getAsDouble());
  }
}

package frc.lib.util;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Distance;

public class Util {

  public static final double kEpsilon = 1e-12;

  /** Prevent this class from being instantiated. */
  private Util() {}

  /** Checks if the given input is within the range (min, max), both exclusive. */
  public static boolean inRange(double v, double min, double max) {
    return v > min && v < max;
  }

  public static boolean epsilonEquals(double a, double b, double epsilon) {
    return (a - epsilon <= b) && (a + epsilon >= b);
  }

  public static boolean epsilonEquals(double a, double b) {
    return epsilonEquals(a, b, kEpsilon);
  }

  public static boolean epsilonEquals(int a, int b, int epsilon) {
    return (a - epsilon <= b) && (a + epsilon >= b);
  }

  public static boolean epsilonEquals(Translation2d a, Translation2d b) {
    return epsilonEquals(a.getX(), b.getX()) || epsilonEquals(a.getY(), b.getY());
  }

  public static boolean epsilonEquals(Translation2d a, Translation2d b, double epsilon) {
    return epsilonEquals(a.getX(), b.getX(), epsilon) && epsilonEquals(a.getY(), b.getY(), epsilon);
  }

  public static boolean epsilonEquals(Translation2d a, Translation2d b, Distance epsilon) {
    return epsilonEquals(a.getX(), b.getX(), epsilon.in(Units.Meters))
        && epsilonEquals(a.getY(), b.getY(), epsilon.in(Units.Meters));
  }

  public static boolean epsilonEquals(ChassisVelocities a, ChassisVelocities b) {
    return epsilonEquals(a.vx, b.vx)
        && epsilonEquals(a.vy, b.vy)
        && epsilonEquals(a.omega, b.omega);
  }

  public static boolean epsilonEquals(
      ChassisVelocities a, ChassisVelocities b, double linearVelocityEpsilon) {
    return epsilonEquals(a.vx, b.vx, linearVelocityEpsilon)
        && epsilonEquals(a.vy, b.vy, linearVelocityEpsilon);
  }

  public static ChassisVelocities transformVelocity(
      ChassisVelocities velocity, Translation2d transform, Rotation2d currentRotation) {
    return new ChassisVelocities(
        velocity.vx
            + velocity.omega
                * (transform.getY() * currentRotation.getCos()
                    - transform.getX() * currentRotation.getSin()),
        velocity.vy
            + velocity.omega
                * (transform.getX() * currentRotation.getCos()
                    - transform.getY() * currentRotation.getSin()),
        velocity.omega);
  }
}

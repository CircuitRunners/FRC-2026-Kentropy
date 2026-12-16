package frc.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.lib.util.SynchronousPIDF;
import frc.robot.RobotConstants;
import frc.robot.generated.TunerConstants;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;

public class DriveConstants {
  public static final AngularVelocity MAX_ANGULAR_VELOCITY =
      Units.RadiansPerSecond.of(11.34 * 0.6); // Theoretical is 11.34 Rad/s
  public static final AngularAcceleration kMaxAngularAcceleration =
      MAX_ANGULAR_VELOCITY
          .times(4.409)
          .per(Units.Second); // Max angular accel is 50 rad/s, so 4.409 times the theoretical max
  // angular vel
  public static final LinearVelocity MAX_SPEED = TunerConstants.kSpeedAt12Volts;
  public static final LinearAcceleration MAX_LINEAR_ACCELERATION =
      Units.MetersPerSecondPerSecond.of(10.0);

  public static final double STEER_JOYSTICK_DEADBAND = 0.05;
  public static final double DRIVE_JOYSTICK_DEADBAND = 0.05;

  public static final Angle driveYawPassToleranceDeg = Units.Degrees.of(15.0);
  public static final Angle driveYawLaunchToleranceDeg = Units.Degrees.of(5.0);

  public static final SynchronousPIDF mAutoAlignHeadingController = getAutoAlignHeadingController();
  public static final SynchronousPIDF mAutoAlignTranslationController =
      getAutoAlignTranslationController();

  public static final ChassisVelocities getPIDToPoseVelocities(Drive drive, Pose2d targetPose) {
    return getPIDToPoseVelocities(
        drive, targetPose, mAutoAlignTranslationController, mAutoAlignHeadingController);
  }

  public static final ChassisVelocities getPIDToPoseVelocities(
      Drive drive,
      Pose2d targetPose,
      SynchronousPIDF translationController,
      SynchronousPIDF headingController) {

    Pose2d currentPose = drive.getPose();
    Translation2d deltaTranslation =
        currentPose.getTranslation().minus(targetPose.getTranslation());
    LinearVelocity velocity =
        Units.MetersPerSecond.of(translationController.calculate(deltaTranslation.getNorm()));
    Rotation2d velocityDirection = deltaTranslation.getAngle().get();
    // if (RobotConstants.isRedAlliance) velocityDirection =
    // velocityDirection.plus(Rotation2d.k180deg);

    headingController.setSetpoint(
        Units.Radians.of(MathUtil.angleModulus(targetPose.getRotation().getRadians()))
            .in(Units.Rotations));

    // LogUtil.recordPose2d("PID To Pose Updater/Target Pose", targetPose);

    ChassisVelocities velocities =
        new ChassisVelocities(
            velocity.times(velocityDirection.getCos()),
            velocity.times(velocityDirection.getSin()),
            Units.RotationsPerSecond.of(
                headingController.calculate(
                    Units.Radians.of(MathUtil.angleModulus(currentPose.getRotation().getRadians()))
                        .in(Units.Rotations))));

    boolean isFlipped = RobotConstants.isRedAlliance;
    return velocities.toRobotRelative(
        isFlipped ? drive.getRotation().plus(Rotation2d.PI) : drive.getRotation());
  }

  public static final SwerveRequest.FieldCentric PIDToPoseRequest =
      new SwerveRequest.FieldCentric()
          .withDeadband(MAX_SPEED.times(STEER_JOYSTICK_DEADBAND).div(10.0))
          .withRotationalDeadband(MAX_ANGULAR_VELOCITY.times(DRIVE_JOYSTICK_DEADBAND).div(10.0))
          .withDriveRequestType(DriveRequestType.Velocity);

  public static SynchronousPIDF getAutoAlignHeadingController() {
    SynchronousPIDF controller = new SynchronousPIDF(5.0, 0.0, 0.0);
    controller.setInputRange(-0.75, 0.75);
    controller.setMaxAbsoluteOutput(MAX_ANGULAR_VELOCITY.in(Units.RotationsPerSecond));
    controller.setContinuous();
    return controller;
  }

  public static SynchronousPIDF getAutoAlignTranslationController() {
    SynchronousPIDF controller = new SynchronousPIDF(3.50, 0.0, 0.0);
    controller.setMaxAbsoluteOutput(MAX_SPEED.in(Units.MetersPerSecond));
    return controller;
  }
}

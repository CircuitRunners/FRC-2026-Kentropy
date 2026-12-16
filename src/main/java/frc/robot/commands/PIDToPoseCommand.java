package frc.robot.commands;

import frc.lib.util.SynchronousPIDF;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.superstructure.Superstructure;
import java.util.Set;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

public class PIDToPoseCommand implements Command {
  Drive drive;
  Superstructure superstructure;
  Pose2d finalPose;
  Rotation2d targetRotation;
  Distance epsilonDist;
  Angle epsilonAngle;
  Debouncer atTarget;
  boolean isAuto;
  SynchronousPIDF translationController;
  SynchronousPIDF headingController;

  @Override
  public void run(Coroutine coro) {
    if (superstructure != null) {
      // superstructure.setPathFollowing(true);
    }
    while (!atEndPose()) {
      // LogUtil.recordPose2d("Auto Align PID/Final Pose", finalPose);
      drive.runVelocity(
          DriveConstants.getPIDToPoseVelocities(
              drive, finalPose, translationController, headingController));
      coro.yield();
    }
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "PIDToPoseCommand";
  }

  @Override
  public void onExit() {
    // superstructure.setPathFollowing(false);
    drive.runVelocity(new ChassisVelocities());
  }

  public PIDToPoseCommand(
      Drive drive,
      Superstructure superstructure,
      Pose2d finalPose,
      Distance epsilonDist,
      Angle epsilonAngle,
      Time delayTime,
      Rotation2d targetRotation,
      SynchronousPIDF translationController,
      SynchronousPIDF headingController) {

    this.drive = drive;
    this.superstructure = superstructure;
    this.finalPose = finalPose;
    this.epsilonDist = epsilonDist;
    this.epsilonAngle = epsilonAngle;
    this.targetRotation = targetRotation.plus(Rotation2d.k180deg);
    this.translationController = translationController;
    this.headingController = headingController;

    atTarget = new Debouncer(delayTime.in(Units.Seconds), DebounceType.RISING);
  }

  public PIDToPoseCommand(
      Drive drive,
      Superstructure superstructure,
      Pose2d finalPose,
      Distance epsilonDist,
      Angle epsilonAngle,
      Time delayTime,
      SynchronousPIDF translationController,
      SynchronousPIDF headingController) {
    this(
        drive,
        superstructure,
        finalPose,
        epsilonDist,
        epsilonAngle,
        delayTime,
        finalPose.getRotation(),
        translationController,
        headingController);
  }

  public PIDToPoseCommand(
      Drive drive,
      Superstructure superstructure,
      Pose2d finalPose,
      Time delayTime,
      Rotation2d targetRotation,
      SynchronousPIDF translationController,
      SynchronousPIDF headingController) {
    this(
        drive,
        superstructure,
        finalPose,
        Units.Centimeters.of(4),
        Units.Degrees.of(.8),
        delayTime,
        targetRotation,
        translationController,
        headingController);
  }

  public PIDToPoseCommand(
      Drive drive,
      Superstructure superstructure,
      Pose2d finalPose,
      Time delayTime,
      SynchronousPIDF translationController,
      SynchronousPIDF headingController) {
    this(
        drive,
        superstructure,
        finalPose,
        delayTime,
        finalPose.getRotation(),
        translationController,
        headingController);
  }

  /**
   * Boolean param was added to avoid confusion with the constructor that would transform a scoring
   * pose from a branch. For example, this is used for our auto align to L1.
   */
  public PIDToPoseCommand(
      Drive drive, Superstructure superstructure, Pose2d rawEndPose, boolean useRaw) {
    this(
        drive,
        superstructure,
        rawEndPose.transformBy(new Transform2d(new Translation2d(), Rotation2d.k180deg)),
        Units.Inches.of(0),
        Units.Degrees.of(0),
        Units.Seconds.of(0),
        rawEndPose.getRotation(),
        DriveConstants.mAutoAlignTranslationController,
        DriveConstants.mAutoAlignHeadingController);
  }

  public PIDToPoseCommand(
      Drive drive,
      Superstructure superstructure,
      Pose2d finalPose,
      Distance epsilonDist,
      Angle epsilonAngle,
      SynchronousPIDF translationController,
      SynchronousPIDF headingController) {
    this(
        drive,
        superstructure,
        finalPose,
        epsilonDist,
        epsilonAngle,
        Units.Seconds.of(0.0),
        finalPose.getRotation(),
        translationController,
        headingController);
  }

  public PIDToPoseCommand(
      Drive drive,
      Superstructure superstructure,
      Pose2d finalPose,
      SynchronousPIDF translationController,
      SynchronousPIDF headingController) {
    this(
        drive,
        superstructure,
        finalPose,
        Units.Seconds.of(0.0),
        translationController,
        headingController);
  }

  public PIDToPoseCommand(Drive drive, Superstructure superstructure, Pose2d finalPose) {
    this(
        drive,
        superstructure,
        finalPose,
        DriveConstants.mAutoAlignTranslationController,
        DriveConstants.mAutoAlignHeadingController);
  }

  public PIDToPoseCommand(
      Drive drive,
      Superstructure superstructure,
      Pose2d finalPose,
      Distance epsilonDist,
      Angle epsilonAngle) {
    this(
        drive,
        superstructure,
        finalPose,
        epsilonDist,
        epsilonAngle,
        DriveConstants.mAutoAlignTranslationController,
        DriveConstants.mAutoAlignHeadingController);
  }

  public PIDToPoseCommand(
      Drive drive,
      Superstructure superstructure,
      Pose2d finalPose,
      Distance epsilonDist,
      Angle epsilonAngle,
      SynchronousPIDF translationController) {
    this(
        drive,
        superstructure,
        finalPose,
        epsilonDist,
        epsilonAngle,
        translationController,
        DriveConstants.mAutoAlignHeadingController);
  }

  /* AUTO ALIGN PID TO POSE COMMANDS */

  public PIDToPoseCommand(
      Drive drive,
      Superstructure superstructure,
      Pose2d finalPose,
      SynchronousPIDF translationController) {
    this(
        drive,
        superstructure,
        finalPose,
        translationController,
        DriveConstants.mAutoAlignHeadingController);
  }

  public boolean atEndPose() {
    Pose2d currentPose = drive.getPose();

    boolean complete =
        atTarget.calculate(
            currentPose.getTranslation().getDistance(finalPose.getTranslation())
                    < epsilonDist.in(Units.Meters)
                && MathUtil.angleModulus(
                        Math.abs(
                            currentPose.getRotation().minus(finalPose.getRotation()).getRadians()))
                    < epsilonAngle.in(Units.Radians));

    // SmartDashboard.putBoolean("Auto Align PID/Completed", complete);
    // SmartDashboard.putBoolean(
    // 		"Auto Align PID/Translation Completed",
    // 		currentPose.getTranslation().getDistance(finalPose.getTranslation()) <
    // epsilonDist.in(Units.Meters));
    // SmartDashboard.putBoolean(
    // 		"Auto Align PID/Rotation Completed",
    // 		MathUtil.angleModulus(Math.abs(currentPose
    // 						.getRotation()
    // 						.minus(finalPose.getRotation())
    // 						.getRadians()))
    // 				< epsilonAngle.in(Units.Radians));
    // SmartDashboard.putNumber(
    // 		"Auto Align PID/Distance Away Inches",
    // 		currentPose.getTranslation().getDistance(finalPose.getTranslation()) * 39.37);

    return complete;
  }

  public Distance distanceFromEnd() {
    return Units.Meters.of(
        drive.getPose().getTranslation().minus(finalPose.getTranslation()).getNorm());
  }

  public Superstructure getSuperstructure() {
    return superstructure;
  }
}

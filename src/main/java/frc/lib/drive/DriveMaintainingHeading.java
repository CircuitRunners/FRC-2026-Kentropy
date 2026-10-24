package frc.lib.drive;

import java.util.Optional;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.util.MathHelpers;
import frc.lib.util.TunableNumber;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import frc.robot.shooting.ShotCalculator;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.superstructure.Superstructure;

public class DriveMaintainingHeading extends Command{
    public DriveMaintainingHeading(
        Drive drivetrain,
        Superstructure superstructure,
        DoubleSupplier throttle,
        DoubleSupplier strafe,
        DoubleSupplier turn,
        DoubleSupplier epsilon
        ) 
    {
        mDrivetrain = drivetrain;
        mSuperstructure = superstructure;
        mThrottleSupplier = throttle;
        mStrafeSupplier = strafe;
        mTurnSupplier = turn;
        mEpsilonSupplier = epsilon;

        driveWithHeading.HeadingController.setPID(
            DriveConstants.kHeadingLockControllerP,
            DriveConstants.kHeadingLockControllerI,
            DriveConstants.kHeadingLockControllerD
        );

        addRequirements(drivetrain);
        setName("Swerve Drive Maintain Heading");

        if (Robot.isSimulation()) {
            driveNoHeading.DriveRequestType = SwerveModule.DriveRequestType.OpenLoopVoltage;
            driveWithHeading.DriveRequestType = SwerveModule.DriveRequestType.OpenLoopVoltage;
        }
    }

    protected Drive mDrivetrain;
    protected Superstructure mSuperstructure;
    private final DoubleSupplier mThrottleSupplier;
    private final DoubleSupplier mStrafeSupplier;
    private final DoubleSupplier mTurnSupplier;
    public final DoubleSupplier mEpsilonSupplier;
    private Optional<Rotation2d> mHeadingSetpoint = Optional.empty();
    private double mJoystickLastTouched = -1;
    private final TunableNumber outreachDriveSpeedScalar =
            new TunableNumber("Outreach Drive Speed Multiplier", 0.3, true);
    
    private final SwerveRequest.FieldCentric driveNoHeading = 
        new SwerveRequest.FieldCentric()
            .withDeadband(
                DriveConstants.kMaxSpeed.times(DriveConstants.kDriveJoystickDeadband)
            )
            .withRotationalDeadband(
                DriveConstants.kMaxAngularRate.times(DriveConstants.kSteerJoystickDeadband)
            )
            .withDriveRequestType(SwerveModule.DriveRequestType.Velocity);
    private final SwerveRequest.FieldCentricFacingAngle driveWithHeading = 
        new SwerveRequest.FieldCentricFacingAngle()
        .withDeadband(DriveConstants.kMaxSpeed.times(DriveConstants.kDriveJoystickDeadband))
        .withDriveRequestType(SwerveModule.DriveRequestType.Velocity);
    private final SwerveRequest.Idle idleRequest = new SwerveRequest.Idle();


    @Override
    public void initialize() {
        mHeadingSetpoint = Optional.empty();
    }

    @Override
    public void execute() {
        double speedScalar = MathUtil.clamp(outreachDriveSpeedScalar.get(), 0.0, 1.0);
        double translationScalar = speedScalar;
        double turnScalar = 0.5 + (0.5 * speedScalar);
        double throttle =
                mThrottleSupplier.getAsDouble()
                        * DriveConstants.kMaxSpeed.in(Units.MetersPerSecond)
                        * translationScalar;
        double strafe =
                mStrafeSupplier.getAsDouble()
                        * DriveConstants.kMaxSpeed.in(Units.MetersPerSecond)
                        * translationScalar;
        double turnFieldFrame = mTurnSupplier.getAsDouble() * turnScalar;
        double epsilon = mEpsilonSupplier.getAsDouble();
        double throttleFieldFrame = RobotConstants.isRedAlliance ? throttle : -throttle;
        double strafeFieldFrame = RobotConstants.isRedAlliance ? strafe : -strafe;
        double translationDeadband =
                DriveConstants.kMaxSpeed.times(DriveConstants.kDriveJoystickDeadband)
                        .in(Units.MetersPerSecond);
        boolean hasTranslationInput =
                Math.abs(throttleFieldFrame) > translationDeadband
                        || Math.abs(strafeFieldFrame) > translationDeadband;
        boolean hasTurnInput = Math.abs(turnFieldFrame) > DriveConstants.kSteerJoystickDeadband;

        if (!DriverStation.isTeleopEnabled()) {
            mDrivetrain.getDrivetrain().setControl(idleRequest);
            mHeadingSetpoint = Optional.empty();
            return;
        }

        if (hasTurnInput) {
            mJoystickLastTouched = Timer.getFPGATimestamp();
        }

        if (hasTurnInput
                || (MathHelpers.epsilonEquals(mJoystickLastTouched, Timer.getFPGATimestamp(), epsilon)
                        && Math.abs(
                                        mDrivetrain.getRobotRelativeChassisSpeeds()
                                                .omegaRadiansPerSecond)
                                > Math.toRadians(10))) {
            
            mDrivetrain.getDrivetrain().setControl(
                    (driveNoHeading
                            .withVelocityX(throttleFieldFrame)
                            .withVelocityY(strafeFieldFrame)
                            .withRotationalRate(
                                    turnFieldFrame
                                            * DriveConstants.kMaxAngularRate.in(Units.RadiansPerSecond))));
            mHeadingSetpoint = Optional.empty();
        } else {
            if (mHeadingSetpoint.isEmpty()) {
                mHeadingSetpoint =
                        Optional.of(mDrivetrain.getPose().getRotation());
            }
            // dont get stuck in trench
            /*if (mSuperstructure.nearTrench && (mSuperstructure.getState() != State.SHOOTING && mSuperstructure.getState() != State.SHOOTINTAKE)) {
                Rotation2d targetAngle = FieldLayout.clampAwayFromTrench(mDrivetrain.getRotation());
                mHeadingSetpoint = Optional.of(targetAngle);

                mDrivetrain.getDrivetrain().setControl(
                    driveWithHeading
                            .withVelocityX(throttleFieldFrame)
                            .withVelocityY(strafeFieldFrame)
                            .withTargetDirection(
                                mHeadingSetpoint.get()
                            )
                );
            } else*/ if (mSuperstructure.shouldHeadingLock()) {
                        final var parameters = ShotCalculator.getInstance(mDrivetrain).getParameters();
                        var speeds = mDrivetrain.getRobotRelativeChassisSpeeds();
                        var x = speeds.vxMetersPerSecond;
                        var y = speeds.vyMetersPerSecond;
                        var total = Math.hypot(x, y);
                        var driveVelocity = parameters.driveVelocity() * Math.max(1.0, total)/DriveConstants.kMaxSpeed.in(Units.MetersPerSecond);
                Rotation2d targetAngle = mSuperstructure.headingSetpoint;

                mDrivetrain.getDrivetrain().setControl(
                    driveWithHeading
                            .withVelocityX(throttleFieldFrame)
                            .withVelocityY(strafeFieldFrame)
                            .withTargetDirection(
                                targetAngle
                            ).withTargetRateFeedforward(driveVelocity)
                );

                // double omegaOutput =
                //     driveVelocity
                //         + (parameters
                //                 .heading()
                //                 .minus(mDrivetrain.getRotation())
                //                 .getRadians()
                //             * DriveConstants.kHeadingLockControllerP)
                //         + ((driveVelocity
                //                 - mDrivetrain.getRobotRelativeChassisSpeeds().omegaRadiansPerSecond)
                //             * DriveConstants.kHeadingLockControllerD);
                // SmartDashboard.putNumber("SOTM/drive ff", driveVelocity);
                // SmartDashboard.putNumber("SOTM/output", omegaOutput);

                // mDrivetrain.getDrivetrain().setControl(
                //     driveNoHeading
                //             .withVelocityX(throttleFieldFrame)
                //             .withVelocityY(strafeFieldFrame)
                //             .withRotationalRate(omegaOutput)
                // );

                mHeadingSetpoint = 
                        Optional.of(mDrivetrain.getPose().getRotation());
              }
             
             else {
                if (!hasTranslationInput) {
                    mDrivetrain.getDrivetrain().setControl(idleRequest);
                } else {
                    mDrivetrain.getDrivetrain().setControl(
                            driveNoHeading
                                .withVelocityX(throttleFieldFrame)
                                .withVelocityY(strafeFieldFrame)
                                .withRotationalRate(
                                        turnFieldFrame
                                                * DriveConstants.kMaxAngularRate.in(Units.RadiansPerSecond)));
                }
             }
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

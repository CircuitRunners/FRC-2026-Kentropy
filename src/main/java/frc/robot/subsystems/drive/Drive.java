package frc.robot.subsystems.drive;

import java.util.Set;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;

import choreo.trajectory.SwerveSample;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.sim.YamsSimulation;
import frc.lib.util.FieldLayout;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class Drive extends SubsystemBase{
    /**
     * Once-per-cycle sample of the drivetrain. Logged as an input so replay serves the same pose,
     * speeds, and module states the match code saw, without logging the odometry thread.
     */
    public static class DriveInputs implements LoggableInputs {
        public Pose2d pose = Pose2d.kZero;
        public ChassisSpeeds speeds = new ChassisSpeeds();
        public SwerveModuleState[] moduleStates = emptyModuleStates();
        public SwerveModuleState[] moduleTargets = emptyModuleStates();
        public double odometryPeriodSeconds = 0.02;
        public int failedDaqs = 0;
        public double[] moduleSupplyCurrentAmps = new double[4];

        @Override
        public void toLog(LogTable table) {
            table.put("Pose", pose);
            table.put("Speeds", speeds);
            table.put("ModuleStates", moduleStates);
            table.put("ModuleTargets", moduleTargets);
            table.put("OdometryPeriodSeconds", odometryPeriodSeconds);
            table.put("FailedDaqs", failedDaqs);
            table.put("ModuleSupplyCurrentAmps", moduleSupplyCurrentAmps);
        }

        @Override
        public void fromLog(LogTable table) {
            pose = table.get("Pose", pose);
            speeds = table.get("Speeds", speeds);
            moduleStates = table.get("ModuleStates", moduleStates);
            moduleTargets = table.get("ModuleTargets", moduleTargets);
            odometryPeriodSeconds = table.get("OdometryPeriodSeconds", odometryPeriodSeconds);
            failedDaqs = table.get("FailedDaqs", failedDaqs);
            moduleSupplyCurrentAmps = table.get("ModuleSupplyCurrentAmps", moduleSupplyCurrentAmps);
        }
    }

    private static SwerveModuleState[] emptyModuleStates() {
        return new SwerveModuleState[] {
            new SwerveModuleState(),
            new SwerveModuleState(),
            new SwerveModuleState(),
            new SwerveModuleState()
        };
    }

    private final DriveInputs driveInputs = new DriveInputs();

    /** State object returned to the rest of the robot. Fields are the sampled inputs, not a live CAN read. */
    private final SwerveDriveState publishedState = new SwerveDriveState();

    /** The swerve drivetrain controller created from tuner constants */
    private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();


    /** The maximum speed of the drivetrain in meters per second at 12V */
    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(Units.MetersPerSecond);

    /** Telemetry object for keeping drivetrain data */
    private final Telemetry telemetry = new Telemetry(MaxSpeed);

    /** A WPILib Field2d object used to display the robot pose in the dashboard */
    private final Field2d elasticPose = new Field2d();

    public Drive() {
        publishedState.Pose = driveInputs.pose;
        publishedState.Speeds = driveInputs.speeds;
        publishedState.ModuleStates = driveInputs.moduleStates;
        publishedState.ModuleTargets = driveInputs.moduleTargets;
        publishedState.ModulePositions = new SwerveModulePosition[] {
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition()
        };
        if (!RobotConstants.isReplay()) {
            drivetrain.registerTelemetry(telemetry::telemeterize);
        }
        SmartDashboard.putData("Drive", this);
        SmartDashboard.putData("Elastic Field 2D", elasticPose);
    }
    
    /**
     * Returns the {@link CommandSwerveDrivetrain} managed by this subsystem.
     * @return The instance of the drivetrain controller.
     */
    public CommandSwerveDrivetrain getDrivetrain() {
        return drivetrain;
    }

    @Override
    /**
     * Samples drivetrain state once per robot cycle, then logs it.
     * Replay replaces the sample with the logged match data before anything else reads it.
     */
    public void periodic() {
        if (!RobotConstants.isReplay()) {
            captureHardwareState();
        }
        Logger.processInputs("Drive", driveInputs);
        publishSampledState();
        outputTelemetry();
    }

    private void captureHardwareState() {
        SwerveDriveState measured = drivetrain.getState();
        driveInputs.pose = measured.Pose == null ? Pose2d.kZero : measured.Pose;
        copySpeeds(measured.Speeds, driveInputs.speeds);
        copyModuleStates(measured.ModuleStates, driveInputs.moduleStates);
        copyModuleStates(measured.ModuleTargets, driveInputs.moduleTargets);
        driveInputs.odometryPeriodSeconds = measured.OdometryPeriod;
        driveInputs.failedDaqs = measured.FailedDaqs;
        captureModuleCurrents();
    }

    private void captureModuleCurrents() {
        SwerveModule<TalonFX, TalonFX, CANcoder>[] modules = getDrivetrain().getModules();
        int count = Math.min(modules.length, driveInputs.moduleSupplyCurrentAmps.length);
        for (int i = 0; i < count; i++) {
            driveInputs.moduleSupplyCurrentAmps[i] =
                    modules[i].getDriveMotor().getSupplyCurrent().getValueAsDouble()
                            + modules[i].getSteerMotor().getSupplyCurrent().getValueAsDouble();
        }
    }

    private void publishSampledState() {
        publishedState.Pose = driveInputs.pose;
        publishedState.Speeds = driveInputs.speeds;
        publishedState.ModuleStates = driveInputs.moduleStates;
        publishedState.ModuleTargets = driveInputs.moduleTargets;
        publishedState.OdometryPeriod = driveInputs.odometryPeriodSeconds;
        publishedState.FailedDaqs = driveInputs.failedDaqs;
    }

    private static void copySpeeds(ChassisSpeeds source, ChassisSpeeds destination) {
        if (source == null) {
            destination.vxMetersPerSecond = 0.0;
            destination.vyMetersPerSecond = 0.0;
            destination.omegaRadiansPerSecond = 0.0;
            return;
        }
        destination.vxMetersPerSecond = source.vxMetersPerSecond;
        destination.vyMetersPerSecond = source.vyMetersPerSecond;
        destination.omegaRadiansPerSecond = source.omegaRadiansPerSecond;
    }

    private static void copyModuleStates(SwerveModuleState[] source, SwerveModuleState[] destination) {
        for (int i = 0; i < destination.length; i++) {
            if (source != null && i < source.length && source[i] != null) {
                destination[i].speedMetersPerSecond = source[i].speedMetersPerSecond;
                destination[i].angle = source[i].angle == null ? Rotation2d.kZero : source[i].angle;
            } else {
                destination[i].speedMetersPerSecond = 0.0;
                destination[i].angle = Rotation2d.kZero;
            }
        }
    }

    /**
     * Outputs telemetry and pose data to SmartDashboard.
     */
    public void outputTelemetry() {
        elasticPose.setRobotPose(getPose());
        double driveSupplyAmps = 0.0;
        for (double amps : driveInputs.moduleSupplyCurrentAmps) {
            Robot.batteryLogger.reportCurrentUsage("Drivebase", amps);
            driveSupplyAmps += Math.abs(amps);
        }
        if (RobotConstants.currentMode == RobotConstants.Mode.SIM) {
            YamsSimulation.setDriveSupplyCurrent(driveSupplyAmps);
        }
    }

     /**
     * Returns the current drivetrain state.
     * @return the most recent {@link SwerveDriveState}.
     */
    public SwerveDriveState getState() {
        return publishedState;
    }

    /**
     * Returns the current pose of the robot on the field.
     * @return The robot's pose as a {@link Pose2d}.
     */
    public Pose2d getPose() {
        return driveInputs.pose;
    }

    public Pose2d getLookaheadPose(Time lookaheadTime) {
        ChassisSpeeds speeds = getRobotRelativeChassisSpeeds();
        Transform2d speedsPose = new Transform2d(
                            speeds.vxMetersPerSecond,
                            speeds.vyMetersPerSecond,
                            Rotation2d.fromRadians(speeds.omegaRadiansPerSecond))
                    .times(lookaheadTime.in(Units.Seconds));
        Pose2d lookaheadPose = getPose().transformBy(speedsPose);
        return lookaheadPose;
    }

    public Rotation2d getRotation() {
        return getPose().getRotation();
    }

    public static boolean onOpponentSide(boolean isRedAlliance, Pose2d pose) {
        return (isRedAlliance
                        && pose.getTranslation().getX()
                                < FieldLayout.kFieldLength.in(Units.Meters) / 2 - DriveConstants.kMidlineBuffer)
                || (!isRedAlliance
                        && pose.getTranslation().getX()
                                > FieldLayout.kFieldLength.in(Units.Meters) / 2 + DriveConstants.kMidlineBuffer);
    }
    public boolean onOpponentSide() {
        return onOpponentSide(RobotConstants.isRedAlliance, this.getPose());
    }

    /**
     * Returns the current robot relative chassis speeds
     * @return the most recent {@link ChassisSpeeds}
     */
    public ChassisSpeeds getRobotRelativeChassisSpeeds() {
        return getState().Speeds;
    }

    /**
     * Returns the current field relative chassis speeds
     * @return the most reccent {@link ChassisSpeeds}
     */
    public ChassisSpeeds getFieldRelativeChassisSpeeds() {
        return ChassisSpeeds.fromRobotRelativeSpeeds(getRobotRelativeChassisSpeeds(), getRotation());
    }

    public void followChoreoTrajectory(SwerveSample sample) {
		getDrivetrain().setControl(
				DriveConstants.getPIDToPoseRequestUpdater(this, sample.getPose()).apply(DriveConstants.PIDToPoseRequest));
	}

    /**
     * Resets the drivetrain's odometry to a specific pose.
     * @param pose The new pose to reset odometry to.
     */
    public void resetPose(Pose2d pose) {
        getDrivetrain().resetPose(pose);
    }

    public Command resetPoseCmd(Pose2d pose) {
		return Commands.runOnce(() -> resetPose(pose));
	}

    /**
     * Stops all the swerve module motors
     */
    public void stopDrive() {
        for (int i = 0; i < 4; i++ ) {
            drivetrain.getModules()[i].getDriveMotor().stopMotor();
         }
    }

    /**
     * Applies a swerve request that sets the swerve drive module states to point inward on the robot in an "X" fashion, creating a natural brake which will oppose any motion.
     * @return the command that brakes the swerve
     */
    public Command brake() {
        return this.getDrivetrain().applyRequest(() -> new SwerveRequest.SwerveDriveBrake()).withName("Brake");
    }
    /**
     * Sets zero velocity
     * @return command
     */
    public Command stopDrivetrain() {
      return Commands.runOnce(() -> getDrivetrain().setControl(new SwerveRequest.ApplyRobotSpeeds().withSpeeds(new ChassisSpeeds())));
    }

    public void driveWarmupCmd() {
        var dt = getDrivetrain();

        // Phoenix control path: shared by auto and teleop
        dt.setControl(new SwerveRequest.ApplyFieldSpeeds());
        Timer.delay(0.05);
        dt.setControl(new SwerveRequest.Idle());

        // Command framework composition path
        Command probe = Commands.sequence(
        Commands.runOnce(() -> {}),
        Commands.waitSeconds(0.0),
        Commands.defer(Commands::none, Set.of()),
        Commands.either(Commands.none(), Commands.none(), () -> true));
        probe.initialize();
        for (int i = 0; i < 4; i++) {
            probe.execute();
        }
        probe.end(true);
    }
}

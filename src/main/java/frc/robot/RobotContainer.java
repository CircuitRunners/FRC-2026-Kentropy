// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import java.util.Optional;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import choreo.auto.AutoFactory;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.lib.command.ContinuousConditionalCommand;
import frc.lib.drive.DriveMaintainingHeading;
import frc.lib.logging.LogUtil;
import frc.lib.util.HubShiftUtil;
import frc.lib.util.TunableNumber;
import frc.robot.auto.AutoConstants;
import frc.robot.controlboard.ControlBoard;
import frc.robot.controlboard.ControlBoardConstants;
import frc.robot.shooting.ShotCalculator;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.TunerConstants;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.intakeDeploy.IntakeDeployConstants;
import frc.robot.subsystems.intakeRollers.IntakeRollers;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;

public class RobotContainer {
    public final Drive drive = new Drive();
    private final IntakeRollers intakeRollers = new IntakeRollers();
    private final IntakeDeploy intakeDeploy = new IntakeDeploy();
    private final Shooter shooter = new Shooter();
    private final Feeder feeder = new Feeder();
    private final Hood hood = new Hood();
    public final Superstructure superstructure = new Superstructure(drive, intakeRollers, intakeDeploy, shooter, feeder, hood);
    private final Vision vision = new Vision(
        drive.getDrivetrain().getVisionConsumer(),
        (RobotBase.isSimulation())
        ? new VisionIOPhotonVisionSim(VisionConstants.leftCameraName, VisionConstants.robotToLeft, drive::getPose)
        : new VisionIOPhotonVision(VisionConstants.leftCameraName, VisionConstants.robotToLeft, drive::getPose)
        // (RobotBase.isSimulation())
        // ? new VisionIOPhotonVisionSim(VisionConstants.rightCameraName, VisionConstants.robotToRight, drive::getPose)
        // : new VisionIOPhotonVision(VisionConstants.rightCameraName, VisionConstants.robotToRight, drive::getPose)
    );

    private final ControlBoard controlBoard = ControlBoard.getInstance(drive, shooter, hood, intakeDeploy, intakeRollers, feeder, superstructure);
    private final ShotCalculator shotCalculator = ShotCalculator.getInstance(drive);

    public static double totalIncrement = 0.0;
    

    private Optional<Boolean> autoWinOverride = Optional.empty();
    private boolean disableAutoSpinup = false;
    private boolean disableStuff = false;

    public ShotCalculator getShotCalculator() {
        return shotCalculator;
    }

    public static TunableNumber autoDelay = new TunableNumber("Auto Delay", 0.0, true);
    public static SendableChooser<Double> autoShootAllFuelTime = new SendableChooser<>();
    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric driveRequest = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors

    public RobotContainer() {
        controlBoard.configureBindings(drive, superstructure);
        configureBindings();
        // RobotConstants.mAutoFactory = new AutoFactory(
		// 		drive::getPose,
		// 		drive.getDrivetrain()::resetPose,
		// 		drive::followChoreoTrajectory,
		// 		true,
		// 		drive);

        // Manual override for alliance: true for red, false for blue
        //When not using manual override leave as true
        RobotConstants.mAutoFactory = new AutoFactory(
				drive::getPose,
				drive.getDrivetrain()::resetPose,
				drive::followChoreoTrajectory,
				false,
				drive);

        CommandScheduler.getInstance().schedule(RobotConstants.mAutoFactory.warmupCmd());
        //superstructure.warmupCmd();

        SmartDashboard.putData("Auto Overrides/Force Win",
            new InstantCommand(() -> autoWinOverride = Optional.of(true)));

        SmartDashboard.putNumber("Total Increment", totalIncrement);

        SmartDashboard.putData("Auto Overrides/Force Loss",
            new InstantCommand(() -> autoWinOverride = Optional.of(false)));

        SmartDashboard.putData("Auto Overrides/Clear",
            new InstantCommand(() -> autoWinOverride = Optional.empty()));

        SmartDashboard.putData("Hub State/Ignore",
        new InstantCommand(() -> superstructure.ignoreHubState = !superstructure.ignoreHubState));

        SmartDashboard.putData("Shooter Idle/Toggle",
        new InstantCommand(() -> disableAutoSpinup = !disableAutoSpinup));

        SmartDashboard.putData("Intake Zero To Deploy",
        new InstantCommand(() -> intakeDeploy.setCurrentPosition(IntakeDeployConstants.kDeployPosition)));

        //SmartDashboard.putData("Vision/Set Current Pose To Vision", resetToVisionPose());

        HubShiftUtil.setAllianceWinOverride(() -> autoWinOverride);

        autoShootAllFuelTime.setDefaultOption("3.0s", 3.0);
        autoShootAllFuelTime.addOption("2.5s", 2.5);
        autoShootAllFuelTime.addOption("2.0s", 2.0);
        autoShootAllFuelTime.addOption("1.5s", 1.5);
        SmartDashboard.putData("Auto Shoot All Fuel Time", autoShootAllFuelTime);

        shooter.setDefaultCommand(
        new ContinuousConditionalCommand(
            shooter.setpointCommand(Shooter.IDLE),
            shooter.followSetpointCommand(
                () -> {
                  var parameters = ShotCalculator.getInstance(drive).getParameters();
                  var shift = HubShiftUtil.getShiftedShiftInfo();
                  if (!parameters.passing()
                      && (shift.active()
                          || shift.remainingTime() < 5.0
                          || superstructure.ignoreHubState)) {
                    return superstructure.shooterSetpoint;
                  } else {
                    return ShotCalculator.passingIdleSpeed;
                  }
                }),
            () -> disableAutoSpinup));

        feeder.setDefaultCommand(
            new ContinuousConditionalCommand(
                feeder.setpointCommand(Feeder.IDLE),
                superstructure.stuff(),
                () -> disableStuff)
        );

        for (SubsystemBase s : new SubsystemBase[] {
	// 		// intakeDeploy,
	// 		// intakeRollers,
	// 		// feeder,
	// 		// superstructure,
            shooter,
            hood
		}) {
			SmartDashboard.putData(s);
		}
    }

    private String getAutoOverrideState() {
        if (autoWinOverride.isEmpty()) {
            return "No Override";
        }
        return autoWinOverride.get() ? "FORCED WIN" : "FORCED LOSS";
    }

    private void configureBindings() {
        //ControlBoardConstants.mOperatorController.rightStick().onTrue(resetToVisionPose());

        RobotModeTriggers.teleop().onTrue(Commands.runOnce(HubShiftUtil::initialize));
        RobotModeTriggers.autonomous().onTrue(Commands.runOnce(HubShiftUtil::initialize));
        RobotModeTriggers.disabled()
        .onTrue(Commands.runOnce(HubShiftUtil::initialize).ignoringDisable(true));
    }

    public void updateDashboardOutputs() {
        // Publish match time
        SmartDashboard.putNumber("Match Time", DriverStation.getMatchTime());

        // Update from HubShiftUtil
        SmartDashboard.putNumber(
            "Shifts/Remaining Shift Time",
            Math.max(HubShiftUtil.getShiftedShiftInfo().remainingTime(), 0.0));
        SmartDashboard.putBoolean("Shifts/Shift Active", HubShiftUtil.getShiftedShiftInfo().active());
        SmartDashboard.putString(
            "Shifts/Game State", HubShiftUtil.getShiftedShiftInfo().currentShift().toString());
        SmartDashboard.putBoolean(
            "Shifts/Active First?",
            DriverStation.getAlliance().orElse(Alliance.Blue) == HubShiftUtil.getFirstActiveAlliance());

        SmartDashboard.putString("Auto Overrides/Current State", getAutoOverrideState());
        SmartDashboard.putBoolean("Auto Overrides/Override Active", autoWinOverride.isPresent());

        SmartDashboard.putBoolean("Hub State/Current Ignore State", superstructure.ignoreHubState);

        SmartDashboard.putNumber("Total Increment", totalIncrement);

        SmartDashboard.putBoolean("Shooter Idle/State", disableAutoSpinup);

        Double selectedShootAllFuelTime = autoShootAllFuelTime.getSelected();
        AutoConstants.shootAllFuelTime = selectedShootAllFuelTime != null ? selectedShootAllFuelTime : 3.0;
        SmartDashboard.putNumber("Auto Shoot All Fuel Time/Selected", AutoConstants.shootAllFuelTime);

        SmartDashboard.putBoolean("Vision/Has Accepted Pose", vision.hasAcceptedVisionPose());
        LogUtil.recordPose2d("Vision pose", vision.getLatestVisionPose());

        SmartDashboard.putString("State", Superstructure.stateToString(superstructure.state));
    }

    public void zeroIntakeDisabled() {
        if (intakeDeploy.getPosition().gte(IntakeDeployConstants.kStowPosition)) {
            intakeDeploy.setCurrentPosition(IntakeDeployConstants.kStowPosition);
        }
    }

    public Command getAutonomousCommand() {
        return Commands.print("No autonomous command configured");
    }

    public final DriveMaintainingHeading driveCommand = new DriveMaintainingHeading(drive, superstructure, () -> ControlBoardConstants.mDriverController.getLeftY(), () -> ControlBoardConstants.mDriverController.getLeftX(), () -> -ControlBoardConstants.mDriverController.getRightX(), () -> superstructure.maintainHeadingEpsilon);

    public void setDriveDefault() {
        drive.setDefaultCommand(
            driveCommand
        );
    }

    // public Command resetToVisionPose() {
    //     return Commands.either(
    //         Commands.runOnce(() -> drive.resetPose(vision.getLatestVisionPose()), drive),
    //         Commands.none(),
    //         vision::hasAcceptedVisionPose)
    //         .ignoringDisable(true);
    // }
}

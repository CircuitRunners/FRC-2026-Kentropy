package frc.robot.auto.autos;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.drive.PIDToPoseCommand;
import frc.robot.auto.AutoConstants;
import frc.robot.auto.AutoHelpers;
import frc.robot.auto.AutoModeBase;
import choreo.auto.AutoFactory;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.superstructure.Superstructure;

public class CenterPreload extends AutoModeBase {
    public CenterPreload(Drive drive, Superstructure superstructure, AutoFactory factory) {
        super(drive, superstructure, factory, "Center Preload");

        prepRoutine(
                // AutoHelpers.resetPoseIfWithoutEstimate(AutoConstants.centerPreloadStart, drive),
                // Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)),
                Commands.deadline(
                        Commands.sequence(
                                new PIDToPoseCommand(drive, superstructure, new Pose2d(new Translation2d(5,5), Rotation2d.k180deg)),
                                drive.stopDrivetrain())));
                                // superstructure.shootWhenReadyPulse()),
                        // superstructure.deployIntake()));

    }
}


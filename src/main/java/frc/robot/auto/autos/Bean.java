package frc.robot.auto.autos;

import choreo.auto.AutoFactory;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.drive.PIDToPoseCommand;
import frc.lib.drive.SOTMTrajectory;
import frc.robot.Robot;
import frc.robot.auto.AutoHelpers;
import frc.robot.auto.AutoModeBase;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.superstructure.Superstructure;

public class Bean extends AutoModeBase {

    public Bean(Drive drive, Superstructure superstructure, AutoFactory factory, boolean mirrorY, boolean following) {
        super(drive, superstructure, factory, "Bean");

        AutoTrajectory startNetural = trajectory("startNeutral", mirrorY);

        AutoTrajectory neutralShoot = trajectory("neutralShoot", mirrorY);
        AutoTrajectory shootSilly = trajectory("shootSilly", mirrorY);
        AutoTrajectory shootNeutral = trajectory("shootNeutral", mirrorY);

        Pose2d startPose = startNetural.getInitialPose().get();

        prepRoutine(
                AutoHelpers.resetPoseIfWithoutEstimate(startPose, drive),
                Commands.deadline(
                        startNetural.cmd().alongWith(Commands.runOnce(() ->superstructure.brakeIntakeRollers(true))),
                        Commands.sequence(
                                superstructure.deployIntake(),
                                Commands.runOnce(() -> superstructure.brakeIntakeRollers(false)),
                                superstructure.runIntakeIfDeployed())),
                        Commands.deadline(
                                neutralShoot.cmd(),
                                superstructure.runIntakeIfDeployed()),     
                        superstructure.autoShootCommand(),
                Commands.deadline(
                        shootSilly.cmd(),
                        superstructure.runIntakeIfDeployed()),
                        superstructure.autoShootCommand(),
                Commands.deadline(
                        shootNeutral.cmd(),
                        Commands.sequence(
                                superstructure.deployIntake(),
                                superstructure.runIntakeIfDeployed()))
        );
                
    }
}
package frc.robot.auto.autos.threeCycle;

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

public class greedySillyHalf extends AutoModeBase {

    public greedySillyHalf(Drive drive, Superstructure superstructure, AutoFactory factory, boolean mirrorY, boolean following) {
        super(drive, superstructure, factory, "greedySillyHalf");

        AutoTrajectory startGreedy = trajectory("startGreedy", mirrorY);
        AutoTrajectory greedyShoot = trajectory("greedyShoot", mirrorY);
        AutoTrajectory shootSilly = trajectory("shootSilly", mirrorY);
        AutoTrajectory shootClose = trajectory("shootClose", mirrorY);

        Pose2d startPose = startGreedy.getInitialPose().get();

        prepRoutine(
                AutoHelpers.resetPoseIfWithoutEstimate(startPose, drive),
                Commands.deadline(
                        startGreedy.cmd().alongWith(Commands.runOnce(() ->superstructure.brakeIntakeRollers(true))),
                        Commands.sequence(
                                superstructure.deployIntake(),
                                Commands.runOnce(() -> superstructure.brakeIntakeRollers(false)),
                                superstructure.runIntakeIfDeployed())),
                Commands.deadline(
                        cmdWithAccuracy(greedyShoot),
                        superstructure.runIntakeIfDeployed()),     
                superstructure.autoShootCommand(),
                Commands.deadline(
                        cmdWithAccuracy(shootSilly),
                        Commands.sequence(
                                superstructure.deployIntake(),
                                superstructure.runIntakeIfDeployed())),
                superstructure.autoShootCommand(),
                Commands.deadline(
                        shootClose.cmd(),
                        Commands.sequence(
                                superstructure.deployIntake(),
                                superstructure.runIntakeIfDeployed()))
        );
                
    }
}
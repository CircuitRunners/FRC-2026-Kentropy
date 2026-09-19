package frc.robot.auto.autos.center;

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

public class centerPreloadSillyHalf extends AutoModeBase {

    public centerPreloadSillyHalf(Drive drive, Superstructure superstructure, AutoFactory factory) {
        super(drive, superstructure, factory, "centerPreloadSillyHalf");

        AutoTrajectory centerDepot = trajectory("centerDepot");
        AutoTrajectory depotShoot = trajectory("depotShoot");
        AutoTrajectory shootSilly = trajectory("shootSilly");
        AutoTrajectory shootClose = trajectory("shootClose");

        Pose2d startPose = centerDepot.getInitialPose().get();
        prepRoutine(
                AutoHelpers.resetPoseIfWithoutEstimate(startPose, drive),
                Commands.deadline(
                        centerDepot.cmd().alongWith(Commands.runOnce(() ->superstructure.brakeIntakeRollers(true))),
                        Commands.sequence(
                                superstructure.deployIntake(),
                                Commands.runOnce(() -> superstructure.brakeIntakeRollers(false)),
                                superstructure.runIntakeIfDeployed())),    
                cmdWithAccuracy(depotShoot),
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
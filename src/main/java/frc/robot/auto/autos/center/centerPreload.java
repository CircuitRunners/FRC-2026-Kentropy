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

public class centerPreload extends AutoModeBase {

    public centerPreload(Drive drive, Superstructure superstructure, AutoFactory factory) {
        super(drive, superstructure, factory, "centerPreload");

        AutoTrajectory centerDepot = trajectory("centerDepot");
        AutoTrajectory depotCenter = trajectory("depotCenter");

        Pose2d startPose = centerDepot.getInitialPose().get();
        prepRoutine(
                AutoHelpers.resetPoseIfWithoutEstimate(startPose, drive),
                Commands.deadline(
                        centerDepot.cmd().alongWith(Commands.runOnce(() ->superstructure.brakeIntakeRollers(true))),
                        Commands.sequence(
                                superstructure.deployIntake(),
                                Commands.runOnce(() -> superstructure.brakeIntakeRollers(false)),
                                superstructure.runIntakeIfDeployed())),    
                cmdWithAccuracy(depotCenter),
                superstructure.autoShootCommand()
        );
                
    }
}
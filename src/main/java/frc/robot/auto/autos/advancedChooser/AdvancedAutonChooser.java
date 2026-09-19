package frc.robot.auto.autos.advancedChooser;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.drive.PIDToPoseCommand;
import frc.robot.auto.AutoConstants;
import frc.robot.auto.AutoHelpers;
import frc.robot.auto.AutoModeBase;

import static edu.wpi.first.units.Units.Newton;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;

import choreo.auto.AutoFactory;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.intakeRollers.IntakeRollers;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.superstructure.Superstructure;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class AdvancedAutonChooser extends AutoModeBase {

    private boolean flip = false;

    public AdvancedAutonChooser(Drive drive, Superstructure superstructure, AutoFactory factory) {
        super(drive, superstructure, factory, "Center Preload");

        prepRoutine(

            Commands.defer(() -> Commands.runOnce(() -> getStr()), Set.of(drive)),
            Commands.defer(() -> resetStarting(), Set.of(drive)),
            Commands.parallel(
            Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)),
            Commands.defer(() -> getCmd(), Set.of(drive))));
    }

    private void getStr() {
        var temp = SmartDashboard.getString("auto string sequence", "error");
        // return SmartDashboard.putString("auto string sequence", autoSequence);
        

        currentAutonArr = temp.split("\\s+");
        if (currentAutonArr[currentAutonArr.length - 1].equals("Right")) {
            flip = true;
        } else {
            flip = false;
        }

        // System.out.println("Current Auton Array: " + String.join(", ", currentAutonArr));
    }

    private String[] currentAutonArr = {};
        private ArrayList<String> available_commands = new ArrayList<>(List.of(
        "centerDepot",
        "depotCenter",
        "depotShoot",
        "depotShootStart",
        "exit",
        "startNeutral",
        "startGreedy",
        "startClose",
        "startSilly",
        "neutralShoot",
        "greedyShoot",
        "closeShoot",
        "shootNeutral",
        "shootGreedy",
        "shootClose",
        "shootSilly"
    ));


    private ArrayList<String> intakeCommands = new ArrayList<>(List.of(
        "centerDepot",
        "startNeutral",
        "startGreedy",
        "startClose",
        "startSilly",
        "neutralShoot",
        "greedyShoot",
        "closeShoot",
        "shootNeutral",
        "shootGreedy",
        "shootClose",
        "shootSilly"
    ));
    private ArrayList<String> shootCommands = new ArrayList<>(List.of(
        "depotCenter",
        "depotShoot",
        "depotShootStart",
        "startSilly",
        "neutralShoot",
        "greedyShoot",
        "closeShoot",
        "shootSilly"
    ));
  
    private Command getCmd() {
        Command str = Commands.none();
        boolean id = false;
        
        for (int i = 0; i < currentAutonArr.length; i++) {
            String s = currentAutonArr[i];
            
            if (available_commands.contains(s)){
                if (id == true){
                    // str = str.andThen(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)));
                    
                    // 1. Create the command for the current trajectory
                    Command currentTrajectory = cmdWithAccuracy(trajectory("" + s, flip));
                    
                    // 2. Wrap only THIS trajectory in a deadline with the intake
                    if (intakeCommands.contains(s)){
                        currentTrajectory = Commands.deadline(currentTrajectory, superstructure.runIntakeIfDeployed());
                    }
                    
                    // 3. Append the grouped trajectory to the main sequence
                    str = str.andThen(currentTrajectory);
                    
                } else {
                    id = true;
                    str = str.andThen(
                        Commands.deadline(
                            cmdWithAccuracy(trajectory("" + s, flip)).alongWith(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true))),
                            Commands.sequence(
                                superstructure.deployIntake(),
                                Commands.runOnce(() -> superstructure.brakeIntakeRollers(false)),
                                superstructure.runIntakeIfDeployed()
                            )
                        )
                    );
                }
                
                if (shootCommands.contains(s)){
                    str = str.andThen(
                        Commands.sequence(
                        Commands.runOnce(() -> drive.stopDrivetrain()),
                        superstructure.autoShootCommand()
                        )
                        );
                }
            }
        }

        return str;
    }
    private Command resetStarting(){
        Command w= AutoHelpers.resetPoseIfWithoutEstimate(trajectory(currentAutonArr[0], flip).getInitialPose().get(), drive);
        return w;
    }
}
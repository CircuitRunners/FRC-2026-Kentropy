package frc.robot.auto.autos;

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
import frc.robot.subsystems.superstructure.Superstructure;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
public class CenterPreload extends AutoModeBase {
    private boolean flip = false;
    private void getStr() {
        var temp = SmartDashboard.getString("auto string sequence", "error");
        // return SmartDashboard.putString("auto string sequence", autoSequence);
        currentAutonArr = temp.split("\\s+");
        if (currentAutonArr[currentAutonArr.length - 1].equals("Right")) {
            flip = true;
        } else {
            flip = false;
        }
    }


    private String[] currentAutonArr = {};
    private ArrayList<String> available_commands = new ArrayList<>(List.of(
        "NeutralToShoot",
        "NeutralToShootClose",
        "NeutralToShootGreedy",
        "NeutralToShootBump",
        "NeutralToShootBumpClose",
        "NeutralToShootBumpGreedy",
        "ShootToNeutral",
        "ShootToNeutralGreedy",
        "ShootToNeutralClose",
        "TrenchToNeutral",
        "TrenchToNeutralGreedy",
        "TrenchToNeutralClose",
        "DepotToCenterShoot",
        "CenterToDepot",
        "ShootToSilly",
        "ShootToSillyBump",
        "TrenchToSilly",
        "TrenchToSillyBump"
    ));
    private ArrayList<String> shootCommands = new ArrayList<>(List.of(
        "NeutralToShoot",
        "NeutralToShootClose",
        "NeutralToShootGreedy",
        "NeutralToShootBump",
        "NeutralToShootBumpClose",
        "NeutralToShootBumpGreedy",
        "DepotToCenterShoot",
        "ShootToSilly",
        "ShootToSillyBump",
        "TrenchToSilly",
        "TrenchToSillyBump"
    ));
    private Command getCmd() {

        Command str = Commands.none();
        boolean id = false;
        for (int i = 0; i < currentAutonArr.length; i++) {
            String s = currentAutonArr[i];
            
            if (available_commands.contains(s)){
                if (id == true){
                    str = str.andThen(cmdWithAccuracy(trajectory("left" + s, flip)));
                }else{
                    str = str.andThen(
                        Commands.deadline(
                            cmdWithAccuracy(trajectory("left" + s, flip)).alongWith(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true))),
                            Commands.sequence(
                                superstructure.deployIntake(),
                                Commands.runOnce(() -> superstructure.brakeIntakeRollers(false)),
                                superstructure.runIntakeIfDeployed()
                            )
                            )
                    );
                }
                if (shootCommands.contains(s)){
                    str = str.andThen(Commands.waitSeconds(AutoConstants.shootAllFuelTime));
                }
            }
        }

        return str;
    }

    private Command resetStarting(){
        Command w= AutoHelpers.resetPoseIfWithoutEstimate(trajectory("left" + currentAutonArr[0], flip).getInitialPose().get(), drive);
        return w;
    }
    public CenterPreload(Drive drive, Superstructure superstructure, AutoFactory factory) {
        super(drive, superstructure, factory, "Center Preload");

        prepRoutine(
            Commands.defer(() -> Commands.runOnce(() -> getStr()), Set.of(drive)),
            Commands.defer(() -> resetStarting(), Set.of(drive)),
            Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)),
            Commands.defer(() -> getCmd(), Set.of(drive)));
    }
}

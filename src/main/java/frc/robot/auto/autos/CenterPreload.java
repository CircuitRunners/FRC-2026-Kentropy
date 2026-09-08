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

    private void getStr() {
        var temp = SmartDashboard.getString("auto string sequence", "error");
        // return SmartDashboard.putString("auto string sequence", autoSequence);
        currentAutonArr = temp.split("\\s+");
        // for (int i = 0; i < 10; i++) {
        //     for (String s: currentAutonArr) {
        //     }
        // }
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
        // if (currentAutonArr.length == 0) {
        //     return Commands.none();
        // }
        // var str = currentAutonArr[0];
        Command str = Commands.none();
        for (String s: currentAutonArr) {
            if (available_commands.contains(s)){
                str = str.andThen(cmdWithAccuracy(trajectory("left" + s, false)));
                if (shootCommands.contains(s)){
                    str = str.andThen(Commands.waitSeconds(AutoConstants.shootAllFuelTime));
                }
            }
        }
        // if (available_commands.contains(str)){
        //     return cmdWithAccuracy(trajectory("left" +str, false));
        // }
        // return Commands.none();
        return str;
    }

    private Command resetStarting(){
        // if (currentAutonArr.length == 0) {

        //     return Commands.none();
        // }

        Command w= AutoHelpers.resetPoseIfWithoutEstimate(trajectory("left" + currentAutonArr[0], false).getInitialPose().get(), drive);
        for (int i = 0; i < 10; i++) {
            for (String s: currentAutonArr) {
                System.out.println(s);
            }
        }
        return w;
    }
    public CenterPreload(Drive drive, Superstructure superstructure, AutoFactory factory) {
        super(drive, superstructure, factory, "Center Preload");

        prepRoutine(
            Commands.defer(() -> Commands.runOnce(() -> getStr()), Set.of(drive)),
            Commands.defer(() -> resetStarting(), Set.of(drive)),
            Commands.defer(() -> getCmd(), Set.of(drive)));



    }
}


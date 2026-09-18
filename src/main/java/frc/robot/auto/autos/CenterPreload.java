// package frc.robot.auto.autos;

// import edu.wpi.first.math.geometry.Pose2d;
// import edu.wpi.first.math.geometry.Rotation2d;
// import edu.wpi.first.math.geometry.Translation2d;
// import edu.wpi.first.wpilibj2.command.Command;
// import edu.wpi.first.wpilibj2.command.Commands;
// import frc.lib.drive.PIDToPoseCommand;
// import frc.robot.auto.AutoConstants;
// import frc.robot.auto.AutoHelpers;
// import frc.robot.auto.AutoModeBase;

// import static edu.wpi.first.units.Units.Newton;

// import java.util.ArrayList;
// import java.util.List;
// import java.util.Set;

// import choreo.auto.AutoFactory;
// import frc.robot.subsystems.drive.Drive;
// import frc.robot.subsystems.feeder.Feeder;
// import frc.robot.subsystems.hood.Hood;
// import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
// import frc.robot.subsystems.intakeRollers.IntakeRollers;
// import frc.robot.subsystems.shooter.Shooter;
// import frc.robot.subsystems.superstructure.Superstructure;
// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

// public class CenterPreload extends AutoModeBase {

//     private boolean flip = false;

//     public CenterPreload(Drive drive, Superstructure superstructure, AutoFactory factory) {
//         super(drive, superstructure, factory, "Center Preload");

//         prepRoutine(

//             Commands.defer(() -> AutoHelpers.resetPoseIfWithoutEstimate(startingPoseResetStarting, drive), Set.of(drive)),
//             Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)),
//             Commands.defer(() -> getCmdCmd, Set.of(drive, superstructure))
//         );
//     }


//     public Command getCmdCmd = Commands.none();
//     public Pose2d startingPoseResetStarting = Pose2d.kZero;


//     public void strModified(String str){
//         if (str == null || str.isBlank()) return;
//         getStr(str);
//         if (currentAutonArr.length > 0) {
//             resetStarting();
//             getCmd();
//         }
//     }

//     private void getStr(String asdf) {
//         // var temp = SmartDashboard.getString("auto string sequence", "error");
//         // return SmartDashboard.putString("auto string sequence", autoSequence);
//         var temp = asdf;

//         currentAutonArr = temp.split("\\s+");
//         if (currentAutonArr[currentAutonArr.length - 1].equals("Right")) {
//             flip = true;
//         } else {
//             flip = false;
//         }

//         // System.out.println("Current Auton Array: " + String.join(", ", currentAutonArr));
//     }

//     private String[] currentAutonArr = {};
//     private ArrayList<String> available_commands = new ArrayList<>(List.of(
//         "centerDepot",
//         "depotCenter",
//         "startNeutral",
//         "startGreedy",
//         "startClose",
//         "startSilly",
//         "neutralShoot",
//         "greedyShoot",
//         "closeShoot",
//         "shootNeutral",
//         "shootGreedy",
//         "shootClose",
//         "shootSilly"
//     ));


//     private ArrayList<String> intakeCommands = new ArrayList<>(List.of(
//         "centerDepot",
//         "startNeutral",
//         "startGreedy",
//         "startClose",
//         "startSilly",
//         "shootNeutral",
//         "shootGreedy",
//         "shootClose",
//         "shootSilly"
//     ));
//     private ArrayList<String> shootCommands = new ArrayList<>(List.of(
//         "neutralShoot",
//         "greedyShoot",
//         "closeShoot",
//         "shootSilly"
//     ));
  
//     // public void getCmd() {
//     //     Command str = Commands.none();
//     //     boolean id = false;
        
//     //     for (int i = 0; i < currentAutonArr.length; i++) {
//     //         String s = currentAutonArr[i];
            
//     //         if (available_commands.contains(s)){
//     //             if (id == true){
//     //                 str = str.andThen(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)));
                    
//     //                 // 1. Create the command for the current trajectory
//     //                 Command currentTrajectory = cmdWithAccuracy(trajectory("" + s, flip));
                    
//     //                 // 2. Wrap only THIS trajectory in a deadline with the intake
//     //                 if (intakeCommands.contains(s)){
//     //                     currentTrajectory = Commands.deadline(currentTrajectory, superstructure.runIntakeIfDeployed());
//     //                 }
                    
//     //                 // 3. Append the grouped trajectory to the main sequence
//     //                 str = str.andThen(currentTrajectory);
                    
//     //             } else {
//     //                 id = true;
//     //                 str = str.andThen(
//     //                     Commands.deadline(
//     //                         cmdWithAccuracy(trajectory("" + s, flip)).alongWith(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true))),
//     //                         Commands.sequence(
//     //                             superstructure.deployIntake(),
//     //                             Commands.runOnce(() -> superstructure.brakeIntakeRollers(false)),
//     //                             superstructure.runIntakeIfDeployed()
//     //                         )
//     //                     )
//     //                 );
//     //             }
                
//     //             if (shootCommands.contains(s)){
//     //                 str = str.andThen(superstructure.autoShootCommand());
//     //             }
//     //         }
//     //     }

//     //     getCmdCmd = str;
//     // }
// //     public void getCmd() {
// //     Command str = Commands.none();
// //     boolean initialized = false;

// //     for (int i = 0; i < currentAutonArr.length; i++) {
// //         String s = currentAutonArr[i];

// //         if (available_commands.contains(s)) {
// //             // Load trajectory safely
// //             Command trajCmd = cmdWithAccuracy(trajectory(s, flip));

// //             if (!initialized) {
// //                 initialized = true;

// //                 // 1. Run brake and deploy setup
// //                 Command setupCmd = Commands.runOnce(() -> superstructure.brakeIntakeRollers(false))
// //                     .andThen(superstructure.deployIntake());

// //                 // 2. Trajectory drives the deadline while intake runs concurrently
// //                 Command initialPath = Commands.deadline(
// //                     trajCmd,
// //                     superstructure.runIntakeIfDeployed()
// //                 );

// //                 str = str.andThen(setupCmd).andThen(initialPath);

// //             } else {
// //                 // Subsequent path segments
// //                 str = str.andThen(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)));

// //                 Command currentTrajectory = trajCmd;
// //                 if (intakeCommands.contains(s)) {
// //                     currentTrajectory = Commands.deadline(currentTrajectory, superstructure.runIntakeIfDeployed());
// //                 }

// //                 str = str.andThen(currentTrajectory);
// //             }

// //             // Append shoot command if string contains shoot token
// //             if (shootCommands.contains(s)) {
// //                 str = str.andThen(superstructure.autoShootCommand());
// //             }
// //         }
// //     }
    

// //     getCmdCmd = str;
// // }
// public void getCmd() {
//         Command str = Commands.none();
//         boolean initialized = false;

//         for (int i = 0; i < currentAutonArr.length; i++) {
//             String s = currentAutonArr[i];

//             if (available_commands.contains(s)) {
//                 Command trajCmd = cmdWithAccuracy(trajectory(s, flip));

//                 if (!initialized) {
//                     initialized = true;

//                     // 1. Instant setup (does not block)
//                     Command setupCmd = Commands.runOnce(() -> superstructure.brakeIntakeRollers(false));

//                     // 2. The intake sequence that happens DURING the drive
//                     Command intakeAction = superstructure.deployIntake()
//                         .andThen(superstructure.runIntakeIfDeployed());

//                     // 3. Deadline: Drive while deploying and spinning intake
//                     Command initialPath = Commands.deadline(
//                         trajCmd,       // The path determines when this group finishes
//                         intakeAction   // Deploys, then spins rollers, all while driving
//                     );

//                     str = str.andThen(setupCmd).andThen(initialPath);

//                 } else {
//                     // Subsequent path segments
//                     str = str.andThen(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)));

//                     Command currentTrajectory = trajCmd;
//                     if (intakeCommands.contains(s)) {
//                         currentTrajectory = Commands.deadline(currentTrajectory, superstructure.runIntakeIfDeployed());
//                     }

//                     str = str.andThen(currentTrajectory);
//                 }

//                 // Append shoot command if string contains shoot token
//                 if (shootCommands.contains(s)) {
//                     str = str.andThen(superstructure.autoShootCommand());
//                 }
//             }
//         }

//         getCmdCmd = str;
//     }
//     // private void resetStarting(){
//     //     // Command w= AutoHelpers.resetPoseIfWithoutEstimate(trajectory(currentAutonArr[0], flip).getInitialPose().get(), drive);
//     //     // return w;
//     //     startingPoseResetStarting = trajectory(currentAutonArr[0], flip).getInitialPose().get();
//     // }
//     private void resetStarting() {
//     if (currentAutonArr.length == 0) return;

//     var traj = trajectory(currentAutonArr[0], flip);
//     if (traj != null) {
//         traj.getInitialPose().ifPresent(pose -> {
//             startingPoseResetStarting = pose;
//         });
//     }
// }
// }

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
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.intakeRollers.IntakeRollers;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.superstructure.Superstructure;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class CenterPreload extends AutoModeBase {

    private boolean flip = false;
    public Pose2d startingPoseResetStarting = Pose2d.kZero;

    public CenterPreload(Drive drive, Superstructure superstructure, AutoFactory factory) {
        super(drive, superstructure, factory, "Center Preload");

        prepRoutine(
            Commands.defer(() -> AutoHelpers.resetPoseIfWithoutEstimate(startingPoseResetStarting, drive), Set.of(drive)),
            Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)),
            
            // FIX: Call getCmd() directly so it generates a fresh command tree every time auton enables
            Commands.defer(() -> getCmd(), Set.of(drive, superstructure))
        );
    }

    public void strModified(String str){
        if (str == null || str.isBlank()) return;
        getStr(str);
        if (currentAutonArr.length > 0) {
            resetStarting();
            // REMOVED: getCmd(); We no longer build the command here. We only build it on Auton Init.
        }
    }

    private void getStr(String asdf) {
        var temp = asdf;

        currentAutonArr = temp.split("\\s+");
        if (currentAutonArr[currentAutonArr.length - 1].equals("Right")) {
            flip = true;
        } else {
            flip = false;
        }
    }

    private String[] currentAutonArr = {};
    private ArrayList<String> available_commands = new ArrayList<>(List.of(
        "centerDepot", "depotCenter", "startNeutral", "startGreedy", 
        "startClose", "startSilly", "neutralShoot", "greedyShoot", 
        "closeShoot", "shootNeutral", "shootGreedy", "shootClose", "shootSilly"
    ));

    private ArrayList<String> intakeCommands = new ArrayList<>(List.of(
        "centerDepot", "startNeutral", "startGreedy", "startClose", 
        "startSilly", "shootNeutral", "shootGreedy", "shootClose", "shootSilly"
    ));
    
    private ArrayList<String> shootCommands = new ArrayList<>(List.of(
        "neutralShoot", "greedyShoot", "closeShoot", "shootSilly"
    ));
  
    // FIX: Change to return the Command instead of void
    public Command getCmd() {
        Command str = Commands.none();
        boolean initialized = false;

        for (int i = 0; i < currentAutonArr.length; i++) {
            String s = currentAutonArr[i];

            if (available_commands.contains(s)) {
                Command trajCmd = cmdWithAccuracy(trajectory(s, flip));

                if (!initialized) {
                    initialized = true;

                    Command setupCmd = Commands.runOnce(() -> superstructure.brakeIntakeRollers(false));

                    Command intakeAction = superstructure.deployIntake()
                        .andThen(superstructure.runIntakeIfDeployed());

                    Command initialPath = Commands.deadline(
                        trajCmd,       
                        intakeAction   
                    );

                    str = str.andThen(setupCmd).andThen(initialPath);

                } else {
                    str = str.andThen(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)));

                    Command currentTrajectory = trajCmd;
                    if (intakeCommands.contains(s)) {
                        currentTrajectory = Commands.deadline(currentTrajectory, superstructure.runIntakeIfDeployed());
                    }

                    str = str.andThen(currentTrajectory);
                }

                if (shootCommands.contains(s)) {
                    str = str.andThen(superstructure.autoShootCommand());
                }
            }
        }

        // FIX: Return the newly generated command group
        return str;
    }

    private void resetStarting() {
        if (currentAutonArr.length == 0) return;

        var traj = trajectory(currentAutonArr[0], flip);
        if (traj != null) {
            traj.getInitialPose().ifPresent(pose -> {
                startingPoseResetStarting = pose;
            });
        }
    }
}
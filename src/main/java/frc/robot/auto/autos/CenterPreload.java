// package frc.robot.auto.autos;

// import edu.wpi.first.wpilibj2.command.Command;
// import edu.wpi.first.wpilibj2.command.Commands;
// import frc.robot.auto.AutoHelpers;
// import frc.robot.auto.AutoModeBase;

// import java.util.Arrays;
// import java.util.List;
// import java.util.Map;
// import java.util.Set;
// import java.util.stream.Collectors;

// import choreo.auto.AutoFactory;
// import choreo.auto.AutoTrajectory;
// import frc.robot.subsystems.drive.Drive;
// import frc.robot.subsystems.superstructure.Superstructure;
// import edu.wpi.first.math.geometry.Pose2d;
// import edu.wpi.first.wpilibj.DriverStation;
// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

// public class CenterPreload extends AutoModeBase {

//     private boolean flip = false;
//     private boolean valid = false;
//     private boolean sideValid = false;
//     private String[] currentAutonArr = {};
//     private String side = "";

//     private enum Start {CENTER, SIDE, NONE}
//     private record Seg(String name, boolean shoot, boolean intake, Start start, List<String> next) {}

//     private static final List<Seg> SEGMENTS = List.of(
//         new Seg("centerDepot", false, true, Start.CENTER, List.of("depotCenter", "depotShoot")),
//         new Seg("depotShoot", true, false, Start.NONE, List.of("shootSilly", "shootClose", "shootGreedy", "shootNeutral", "exit")),
//         new Seg("depotCenter", true, false, Start.NONE, List.of()),
//         new Seg("startNeutral", false, true, Start.SIDE, List.of("neutralShoot")),
//         new Seg("startGreedy", false, true, Start.SIDE, List.of("greedyShoot")),
//         new Seg("startClose", false, true, Start.SIDE, List.of("closeShoot")),
//         new Seg("startSilly", true, true, Start.SIDE, List.of("shootSilly", "shootClose", "shootGreedy", "shootNeutral", "exit")),
//         new Seg("neutralShoot", true, true, Start.NONE, List.of("shootSilly", "shootClose", "shootGreedy", "shootNeutral", "exit")),
//         new Seg("greedyShoot", true, true, Start.NONE, List.of("shootSilly", "shootClose", "shootGreedy", "shootNeutral", "exit")),
//         new Seg("closeShoot", true, true, Start.NONE, List.of("shootSilly", "shootClose", "shootGreedy", "shootNeutral", "exit")),
//         new Seg("shootNeutral", false, true, Start.NONE, List.of("neutralShoot")),
//         new Seg("shootGreedy", false, true, Start.NONE, List.of("greedyShoot")),
//         new Seg("shootClose", false, true, Start.NONE, List.of("closeShoot")),
//         new Seg("shootSilly", true, true, Start.NONE, List.of("shootSilly", "shootClose", "shootGreedy", "shootNeutral", "exit")),  
//         new Seg("exit", false, false, Start.NONE, List.of())
//     );

//     private static final Map<String, Seg> BY_NAME = SEGMENTS.stream().collect(Collectors.toMap(Seg::name, s -> s));

//     public CenterPreload(Drive drive, Superstructure superstructure, AutoFactory factory) {
//         super(drive, superstructure, factory, "Center Preload");

//         prepRoutine(
//             Commands.defer(() -> Commands.runOnce(() -> getStr()), Set.of(drive)),
//             Commands.defer(() -> resetStarting(), Set.of(drive)),
//             Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)),
//             Commands.defer(() -> valid
//                 ? getCmd()
//                 : (sideValid ? fallBack() : superstructure.autoShootCommand()),
//             Set.of(drive))
//         );
//     }

//     private void getStr() {
//         valid = false;
//         sideValid = false;
//         currentAutonArr = new String[0];

//         var raw = SmartDashboard.getString("auto string sequence", "");
//         var parts = raw.trim().split("\\s+");

//         if (parts.length < 1 || !List.of("Left", "Center", "Right").contains(parts[0])) {
//             DriverStation.reportError("Bad side token: '" + raw + "' — open-loop fallback", false);
//             return;
//         }

//         side = parts[0];
//         flip = side.equals("Right");
//         sideValid = true;

//         if (parts.length < 2) {
//             DriverStation.reportError("No segments selected — path fallback", false);
//             return;
//         }

//         var segs = Arrays.copyOfRange(parts, 1, parts.length);

//         for (int i = 0; i < segs.length; i++) {
//             String s = segs[i];
//             if (!BY_NAME.containsKey(s)) {
//                 DriverStation.reportError("Unknown segment '" + s + "' — path fallback", false);
//                 return;
//             }
//             if (trajectory(s, flip).getInitialPose().isEmpty()) {
//                 DriverStation.reportError("Missing trajectory '" + s + "' — path fallback", false);
//                 return;
//             }
//             if (i > 0 && !BY_NAME.get(segs[i - 1]).next().contains(s)) {
//                 DriverStation.reportError(s + " can't follow " + segs[i - 1] + " — path fallback", false);
//                 return;
//             }
//         }

//         currentAutonArr = segs;
//         valid = true;
//         System.out.println("Auto sequence: " + String.join(", ", segs));
//     }
  
//     private Command getCmd() {
//         Command str = Commands.none();
//         boolean firstSegment = true;

//         for (String s : currentAutonArr) {
//             Seg seg = BY_NAME.get(s);

//             if (firstSegment) {
//                 firstSegment = false;
//                 str = str.andThen(
//                     Commands.deadline(
//                         (seg.shoot() ? cmdWithAccuracy(trajectory(s, flip)) : trajectory(s, flip).cmd())
//                             .alongWith(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true))),
//                         Commands.sequence(
//                             superstructure.deployIntake(),
//                             Commands.runOnce(() -> superstructure.brakeIntakeRollers(false)),
//                             superstructure.runIntakeIfDeployed()
//                         )
//                     )
//                 );
//             } else {
//                 str = str.andThen(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)));

//                 Command currentTrajectory = seg.shoot() ? cmdWithAccuracy(trajectory(s, flip)) : trajectory(s, flip).cmd();
//                 if (seg.intake()) {
//                     currentTrajectory = Commands.sequence(
//                         Commands.runOnce(() -> superstructure.brakeIntakeRollers(false)),
//                         Commands.deadline(currentTrajectory, superstructure.runIntakeIfDeployed())
//                     );
//                 }
//                 str = str.andThen(currentTrajectory);
//             }

//             if (seg.shoot()) {
//                 str = str.andThen(superstructure.autoShootCommand());
//             }
//         }

//         return str;
//     }

//     private Command resetStarting() {
//         if (!valid) return Commands.none();
//         var pose = trajectory(currentAutonArr[0], flip).getInitialPose();
//         if (pose.isEmpty()) return Commands.none();
//         return AutoHelpers.resetPoseIfWithoutEstimate(pose.get(), drive);
//     }

//     private Command fallBack() {
//         return side.equals("Center") ? centerFallBack() : sideFallBack();
//     }

//     private Command sideFallBack() {
//         AutoTrajectory startToNeutral = trajectory("startNeutral", flip);
//         AutoTrajectory neutralToShoot = trajectory("neutralShoot", flip);
//         AutoTrajectory shootToSilly = trajectory("shootSilly", flip);
//         Pose2d startPose = startToNeutral.getInitialPose().get();

//         return Commands.sequence(
//             AutoHelpers.resetPoseIfWithoutEstimate(startPose, drive),
//             Commands.deadline(
//                 startToNeutral.cmd().alongWith(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true))),
//                 Commands.sequence(
//                     superstructure.deployIntake(),
//                     Commands.runOnce(() -> superstructure.brakeIntakeRollers(false)),
//                     superstructure.runIntakeIfDeployed())),
//             Commands.deadline(
//                 cmdWithAccuracy(neutralToShoot),
//                 superstructure.runIntakeIfDeployed().withTimeout(1.0)),
//             superstructure.autoShootCommand(),
//             Commands.deadline(
//                 cmdWithAccuracy(shootToSilly),
//                 superstructure.runIntakeIfDeployed()),
//             superstructure.autoShootCommand());
//     }

//     private Command centerFallBack() {
//         AutoTrajectory centerToDepot = trajectory("centerDepot", flip);
//         AutoTrajectory depotToCenter = trajectory("depotCenter", flip);
//         Pose2d startPose = centerToDepot.getInitialPose().get();

//         return Commands.sequence(
//             AutoHelpers.resetPoseIfWithoutEstimate(startPose, drive),
//             Commands.deadline(
//                 centerToDepot.cmd().alongWith(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true))),
//                 Commands.sequence(
//                     superstructure.deployIntake(),
//                     Commands.runOnce(() -> superstructure.brakeIntakeRollers(false)),
//                     superstructure.runIntakeIfDeployed())),
//             cmdWithLessAccuracy(depotToCenter),
//             superstructure.autoShootCommand());
//     }

//     public static void publishManifest() {
//         for (Seg s : SEGMENTS) {
//             for (String n : s.next()) {
//                 if (!BY_NAME.containsKey(n)) {
//                     DriverStation.reportError("Manifest: '" + s.name() + "' references unknown '" + n + "'", false);
//                 }
//             }
//         }

//         StringBuilder sb = new StringBuilder("[");
//         for (int i = 0; i < SEGMENTS.size(); i++) {
//             Seg s = SEGMENTS.get(i);
//             if (i > 0) sb.append(',');
//             sb.append("{\"name\":\"").append(s.name())
//             .append("\",\"shoot\":").append(s.shoot())
//             .append(",\"intake\":").append(s.intake())
//             .append(",\"start\":\"").append(s.start())
//             .append("\",\"next\":[");
//             for (int j = 0; j < s.next().size(); j++) {
//                 if (j > 0) sb.append(',');
//                 sb.append('"').append(s.next().get(j)).append('"');
//             }
//             sb.append("]}");
//         }
//         SmartDashboard.putString("auto manifest", sb.append(']').toString());
//     }
    

// }


package frc.robot.auto.autos;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.drive.PIDToPoseCommand;
import frc.robot.auto.AutoConstants;
import frc.lib.drive.PIDToPoseCommand;
import frc.robot.auto.AutoConstants;
import frc.robot.auto.AutoHelpers;
import frc.robot.auto.AutoModeBase;

import static edu.wpi.first.units.Units.Newton;

import java.util.ArrayList;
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
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.intakeRollers.IntakeRollers;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.superstructure.Superstructure;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class CenterPreload extends AutoModeBase {

    private boolean flip = false;

    public CenterPreload(Drive drive, Superstructure superstructure, AutoFactory factory) {
        super(drive, superstructure, factory, "Center Preload");

        prepRoutine(


            Commands.defer(() -> Commands.runOnce(() -> getStr()), Set.of(drive)),
            Commands.defer(() -> resetStarting(), Set.of(drive)),
            Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)),
            Commands.defer(() -> getCmd(), Set.of(drive)));
            Commands.defer(() -> getCmd(), Set.of(drive)));
    }

    private void getStr() {
        var temp = SmartDashboard.getString("auto string sequence", "error");
        // return SmartDashboard.putString("auto string sequence", autoSequence);
        

        currentAutonArr = temp.split("\\s+");
        if (currentAutonArr[currentAutonArr.length - 1].equals("Right")) {
            flip = true;
        } else {
            flip = false;
        var temp = SmartDashboard.getString("auto string sequence", "error");
        // return SmartDashboard.putString("auto string sequence", autoSequence);
        

        currentAutonArr = temp.split("\\s+");
        if (currentAutonArr[currentAutonArr.length - 1].equals("Right")) {
            flip = true;
        } else {
            flip = false;
        }

        System.out.println("Current Auton Array: " + String.join(", ", currentAutonArr));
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
                    str = str.andThen(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)));
                    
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
                    str = str.andThen(superstructure.autoShootCommand());
                }
        boolean id = false;
        
        for (int i = 0; i < currentAutonArr.length; i++) {
            String s = currentAutonArr[i];
            
            if (available_commands.contains(s)){
                if (id == true){
                    str = str.andThen(Commands.runOnce(() -> superstructure.brakeIntakeRollers(true)));
                    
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
                    str = str.andThen(superstructure.autoShootCommand());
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

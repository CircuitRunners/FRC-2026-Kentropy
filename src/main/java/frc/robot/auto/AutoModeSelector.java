package frc.robot.auto;

import java.util.EnumSet;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import edu.wpi.first.networktables.NetworkTableEvent;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.RobotContainer;
import frc.robot.auto.autos.advancedChooser.AdvancedAutonChooser;
import frc.robot.auto.autos.advancedChooser.CenterPreload;
import frc.robot.auto.autos.threeCycle.*;
import frc.robot.auto.autos.twoCycle.*;
import frc.robot.auto.autos.center.*;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.superstructure.Superstructure;
public class AutoModeSelector {

	private AutoChooser mAutoChooser = new AutoChooser();	
    private String autoSequence = "";
	public static CenterPreload instance;
	private StringSubscriber autoStringSub;


	public AutoModeSelector(Drive drive, Superstructure superstructure, AutoFactory factory) {

		mAutoChooser.addRoutine("Advanced Auton Chooser", () -> new AdvancedAutonChooser(drive, superstructure, factory).getRoutine());

		//2.5 cycle
		mAutoChooser.addRoutine("[LEFT] Neutral, Silly, 2.5", () -> new neutralSillyHalf(drive, superstructure, factory, false, false).getRoutine());
		mAutoChooser.addRoutine("[RIGHT] Neutral, Silly, 2.5", () -> new neutralSillyHalf(drive, superstructure, factory, true, false).getRoutine());
		mAutoChooser.addRoutine("[LEFT] Greedy, Silly, 2.5", () -> new greedySillyHalf(drive, superstructure, factory, false, false).getRoutine());
		mAutoChooser.addRoutine("[RIGHT] Greedy, Silly, 2.5", () -> new greedySillyHalf(drive, superstructure, factory, true, false).getRoutine());
		mAutoChooser.addRoutine("[LEFT] Close, Silly, 2.5", () -> new closeSillyHalf(drive, superstructure, factory, false, false).getRoutine());
		mAutoChooser.addRoutine("[RIGHT] Close, Silly, 2.5", () -> new closeSillyHalf(drive, superstructure, factory, true, false).getRoutine());
		mAutoChooser.addRoutine("[LEFT] Double Silly, 2.5", () -> new doubleSillyHalf(drive, superstructure, factory, false, false).getRoutine());
		mAutoChooser.addRoutine("[RIGHT] Double Silly, 2.5", () -> new doubleSillyHalf(drive, superstructure, factory, true, false).getRoutine());

		//2 cycle
		mAutoChooser.addRoutine("[LEFT] Neutral, Silly", () -> new neutralSilly(drive, superstructure, factory, false, true).getRoutine());
		mAutoChooser.addRoutine("[RIGHT] Neutral, Silly", () -> new neutralSilly(drive, superstructure, factory, true, true).getRoutine());
		mAutoChooser.addRoutine("[LEFT] Greedy, Silly", () -> new greedySilly(drive, superstructure, factory, false, true).getRoutine());
		mAutoChooser.addRoutine("[RIGHT] Greedy, Silly", () -> new greedySilly(drive, superstructure, factory, true, true).getRoutine());
		mAutoChooser.addRoutine("[LEFT] Close, Silly", () -> new closeSilly(drive, superstructure, factory, false, true).getRoutine());
		mAutoChooser.addRoutine("[RIGHT] Close, Silly", () -> new closeSilly(drive, superstructure, factory, true, true).getRoutine());
		mAutoChooser.addRoutine("[LEFT] Double Silly", () -> new doubleSilly(drive, superstructure, factory, false, true).getRoutine());
		mAutoChooser.addRoutine("[RIGHT] Double Silly", () -> new doubleSilly(drive, superstructure, factory, true, true).getRoutine());

		//Center
		mAutoChooser.addRoutine("Center Preload", () -> new centerPreload(drive, superstructure, factory).getRoutine());
		mAutoChooser.addRoutine("[LEFT] Center Preload, Silly", () -> new centerPreloadSilly(drive, superstructure, factory).getRoutine());
		mAutoChooser.addRoutine("[LEFT] Center Preload, Silly, 2.5", () -> new centerPreloadSillyHalf(drive, superstructure, factory).getRoutine());

		mAutoChooser.select("Advanced Auton Chooser"); // default option
		
		instance = new CenterPreload(drive, superstructure, factory);
		detectAutonStringChange();
		mAutoChooser.addRoutine("Advanced Auton Chooser", () -> instance.getRoutine());

		SmartDashboard.putData(mAutoChooser);
        SmartDashboard.putString("Auton String Sequence", autoSequence);
	}

	public Command getSelectedCommand() {
		return mAutoChooser.selectedCommandScheduler(); 
	}

	public AutoChooser getAutoChooser() {
		return mAutoChooser;
	}

	// public void detectAutonStringChange() {
    //     autoStringSub = NetworkTableInstance.getDefault()
    //         .getStringTopic("SmartDashboard/auto string sequence")
    //         .subscribe("error");

    //     NetworkTableInstance.getDefault().addListener(
    //         autoStringSub,
    //         EnumSet.of(NetworkTableEvent.Kind.kValueAll),
    //         event -> {
    //             String updatedSequence = event.valueData.value.getString();
    //             System.out.println("Auto string updated to: " + updatedSequence);
                
    //             onAutoStringChanged(updatedSequence);
    //         }
    //     );
    // }
	// public void detectAutonStringChange() {
	// 	autoStringSub = NetworkTableInstance.getDefault()
	// 		.getStringTopic("SmartDashboard/auto string sequence")
	// 		.subscribe("error");

	// 	NetworkTableInstance.getDefault().addListener(
	// 		autoStringSub,
	// 		EnumSet.of(NetworkTableEvent.Kind.kValueAll),
	// 		event -> {
	// 			String updatedSequence = event.valueData.value.getString();
	// 			System.out.println("Auto string updated to: " + updatedSequence);
				
	// 			CommandScheduler.getInstance().schedule(
	// 				Commands.runOnce(() -> onAutoStringChanged(updatedSequence))
	// 			);
	// 		}
	// 	);
	// }
	public void detectAutonStringChange() {
    NetworkTableInstance.getDefault().addListener(
        NetworkTableInstance.getDefault().getTable("SmartDashboard").getTopic("auto string sequence"),
        EnumSet.of(
            NetworkTableEvent.Kind.kValueAll, 
            NetworkTableEvent.Kind.kImmediate
        ),
        event -> {
            if (event.valueData != null && event.valueData.value != null) {
                String updatedSequence = event.valueData.value.getString();
                System.out.println("Auto string updated to: " + updatedSequence);
                
                // Direct call works instantly in disabled mode
                CommandScheduler.getInstance().schedule(
                        Commands.runOnce(() -> onAutoStringChanged(updatedSequence))
                                .ignoringDisable(true)
                    );
            }
        }
    );
}
	public String lastString;
    private void onAutoStringChanged(String updatedSequence) {
		instance.strModified(updatedSequence);
		lastString = updatedSequence;
    }

	public void updateAutoCommand(){
		if (lastString != null){
			onAutoStringChanged(lastString);
		}
	}

}
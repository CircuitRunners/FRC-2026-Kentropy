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
import frc.robot.auto.autos.AdvancedAutonChooser;
import frc.robot.auto.autos.Bean;
import frc.robot.auto.autos.CenterPreload;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.superstructure.Superstructure;
public class AutoModeSelector {

	private AutoChooser mAutoChooser = new AutoChooser();	
    private String autoSequence = "";
	public static CenterPreload instance;
	private StringSubscriber autoStringSub;


	public AutoModeSelector(Drive drive, Superstructure superstructure, AutoFactory factory) {

		mAutoChooser.addRoutine("Advanced Auton Chooser", () -> new AdvancedAutonChooser(drive, superstructure, factory).getRoutine());
		mAutoChooser.addRoutine("[LEFT] Bean", () -> new Bean(drive, superstructure, factory, false, false).getRoutine());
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
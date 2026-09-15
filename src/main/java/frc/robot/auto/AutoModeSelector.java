package frc.robot.auto;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotContainer;
import frc.robot.auto.autos.CenterPreload;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.superstructure.Superstructure;
public class AutoModeSelector {

	private AutoChooser mAutoChooser = new AutoChooser();	
    private String autoSequence = "";

	public AutoModeSelector(Drive drive, Superstructure superstructure, AutoFactory factory) {

		mAutoChooser.addRoutine("[CENTER] Center Preload", () -> new CenterPreload(drive, superstructure, factory).getRoutine());

		SmartDashboard.putData(mAutoChooser);
        SmartDashboard.putString("auto string sequence", autoSequence);
	}

	public Command getSelectedCommand() {
		return mAutoChooser.selectedCommandScheduler(); 
	}

	public AutoChooser getAutoChooser() {
		return mAutoChooser;
	}

}
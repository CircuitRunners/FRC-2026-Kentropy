package frc.robot.auto;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import edu.wpi.first.networktables.NetworkTableEvent;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringSubscriber;
import frc.robot.subsystems.drive.Drive;

public class AutoModeSelector {

	private AutoChooser mAutoChooser = new AutoChooser();	


	public AutoModeSelector(Drive drive, AutoFactory factory) {
		SmartDashboard.putData(mAutoChooser);
	}

	public Command getSelectedCommand() {
		return mAutoChooser.selectedCommandScheduler(); 
	}

	public AutoChooser getAutoChooser() {
		return mAutoChooser;
	}
}
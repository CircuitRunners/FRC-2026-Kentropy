package frc.robot.auto;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotContainer;
import frc.robot.auto.autos.AdvancedAutonChooser;
import frc.robot.auto.autos.Bean;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.superstructure.Superstructure;
public class AutoModeSelector {

	private AutoChooser mAutoChooser = new AutoChooser();	
    private String autoSequence = "";

	public AutoModeSelector(Drive drive, Superstructure superstructure, AutoFactory factory) {

		mAutoChooser.addRoutine("Advanced Auton Chooser", () -> new AdvancedAutonChooser(drive, superstructure, factory).getRoutine());
		mAutoChooser.addRoutine("[LEFT] Bean", () -> new Bean(drive, superstructure, factory, false, false).getRoutine());
		mAutoChooser.select("Advanced Auton Chooser"); // default option
		

		SmartDashboard.putData(mAutoChooser);
        SmartDashboard.putString("Auton String Sequence", autoSequence);
	}

	public Command getSelectedCommand() {
		return mAutoChooser.selectedCommandScheduler(); 
	}

	public AutoChooser getAutoChooser() {
		return mAutoChooser;
	}

}
package frc.robot.controlboard;

import java.util.ResourceBundle.Control;

import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.superstructure.Superstructure;

public class ControlBoard {
    private Drive drive;
    private Superstructure superstructure;

    public ControlBoard(Drive drive, Superstructure superstructure) {
        this.drive = drive;
        this.superstructure = superstructure;
    }
    
    private static ControlBoard instance = null;

    public static ControlBoard getInstance(Drive drive, Superstructure superstructure) {
        if (instance == null) {
            instance = new ControlBoard(drive, superstructure);
        }
        return instance;
    }

    private CommandXboxController driver = ControlBoardConstants.mDriverController;
	private CommandXboxController operator = ControlBoardConstants.mOperatorController;

    public void configureBindings(Drive drive, Superstructure superstructure) {
		driver.start()
				.onTrue(Commands.runOnce(
								() -> drive.getDrivetrain().seedFieldCentric(), drive)
						.ignoringDisable(true));

		operator.rightStick()
				.onTrue(Commands.runOnce(
								() -> drive.getDrivetrain().seedFieldCentric(), drive)
						.ignoringDisable(true));
		driverControls();
		debugControls();
	}

    public void driverControls() {
        Superstructure s = superstructure;

    }

    public void debugControls() {}
}

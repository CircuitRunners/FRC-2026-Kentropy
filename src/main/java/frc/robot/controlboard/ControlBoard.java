package frc.robot.controlboard;

import static frc.robot.subsystems.superstructure.Superstructure.WantedState.*;

import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.superstructure.Superstructure;
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.units.measure.Time;

public class ControlBoard {
  private Superstructure superstructure;

  private CommandXboxController driver = ControlBoardConstants.driverController;
  private CommandXboxController operator = ControlBoardConstants.operatorController;

  public ControlBoard(Superstructure superstructure) {
    this.superstructure = superstructure;
  }

  public void configureBindings(Drive drive, Superstructure superstructure) {
    driver.menu().onTrue(drive.seedFieldCentric());
    driverControls();
    debugControls();
  }

  public void driverControls() {
    driver
        .leftTrigger()
        .onTrue(superstructure.setWantedStateCommand(INTAKING))
        .onFalse(superstructure.setWantedStateCommand(DEPLOYED));

    driver
        .x()
        .onTrue(superstructure.setWantedStateCommand(SPIN_UP))
        .onFalse(superstructure.setWantedStateCommand(DEPLOYED));

    driver
        .rightTrigger()
        .onTrue(superstructure.setWantedStateCommand(OUTTAKING))
        .onFalse(superstructure.setWantedStateCommand(DEPLOYED));

    driver.leftBumper().onTrue(superstructure.setWantedStateCommand(STOW));
  }

  public void debugControls() {}

  public Command rumbleCommand(Time duration) {
    return Command.sequence(
            Command.noRequirements(
                    coro -> {
                      setLeftRumble(true);
                    })
                .named("Rumble On"),
            Command.waitFor(duration).named("Wait for" + duration + duration.toString()),
            Command.noRequirements(
                    coro -> {
                      setLeftRumble(false);
                    })
                .named("Rumble Off"))
        .withAutomaticName(); // TODO: turn rumble off when interrupted
  }

  public void setLeftRumble(boolean on) {
    ControlBoardConstants.driverController
        .getHID()
        .setRumble(RumbleType.LEFT_RUMBLE, on ? 1.0 : 0.0);
  }

  public void setRightRumble(boolean on) {
    ControlBoardConstants.driverController
        .getHID()
        .setRumble(RumbleType.RIGHT_RUMBLE, on ? 1.0 : 0.0);
  }
}

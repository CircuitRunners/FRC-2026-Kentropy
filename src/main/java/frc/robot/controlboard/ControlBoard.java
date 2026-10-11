package frc.robot.controlboard;

import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.util.HubShiftUtil;
import frc.robot.shooting.ShotCalculator;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.intakeDeploy.IntakeDeployConstants;
import frc.robot.subsystems.intakeRollers.IntakeRollers;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.superstructure.Superstructure;

public class ControlBoard {
    private Drive drive;
	private Shooter shooter;
	private Hood hood;
    private IntakeDeploy intakeDeploy;
	private IntakeRollers intakeRollers;
	private Feeder feeder;
	private Superstructure superstructure;

    public ControlBoard(Drive drive, Shooter shooter, Hood hood, IntakeDeploy intakeDeploy, IntakeRollers intakeRollers, Feeder feeder, Superstructure superstructure) {
        this.drive = drive;
		this.shooter = shooter;
		this.hood = hood;
		this.intakeDeploy = intakeDeploy;
		this.intakeRollers = intakeRollers;
		this.feeder = feeder;
        this.superstructure = superstructure;
    }
    
    private static ControlBoard instance = null;

    public static ControlBoard getInstance(Drive drive, Shooter shooter, Hood hood, IntakeDeploy intakeDeploy, IntakeRollers intakeRollers, Feeder feeder, Superstructure superstructure) {
        if (instance == null) {
            instance = new ControlBoard(drive, shooter, hood, intakeDeploy, intakeRollers, feeder, superstructure);
        }
        return instance;
    }

    private CommandXboxController driver = ControlBoardConstants.mDriverController;
	private CommandXboxController operator = ControlBoardConstants.mOperatorController;

    private Trigger hubActiveOrPassing =
        new Trigger(() -> HubShiftUtil.getShiftedShiftInfo().active() || ShotCalculator.getInstance(drive).getParameters().passing());

    public void configureBindings(Drive drive, Superstructure superstructure) {
		driver.start()
				.onTrue(Commands.runOnce(
								() -> drive.getDrivetrain().seedFieldCentric(), drive)
						.ignoringDisable(true));
		driverControls();
		debugControls();
	}

    public void driverControls() {
        Superstructure s = superstructure;

        Trigger inLaunchingTolerance = 
          new Trigger(
            () ->
                (!s.headingLockToggle || s.atShotGoal() || RobotState.isAutonomous()
          ));

		Trigger hopperFull = new Trigger(() -> s.hopperFull());

		Trigger intaking = driver.leftTrigger(0.1).and(driver.rightTrigger().negate());

        intaking
 				.whileTrue(
 						s.runIntakeIfDeployed());
		
		hopperFull.and(intaking)
			.onTrue(
				rumbleCommand(Units.Seconds.of(0.5)));

		driver.x().whileTrue(s.exhaust());

        driver.leftBumper().onTrue(s.stowIntake());

		driver.leftStick().onTrue(Commands.runOnce(() -> superstructure.changeIncrement(-12.5)));

		driver.rightStick().onTrue(Commands.runOnce(() -> superstructure.changeIncrement(12.5)));

        driver.rightTrigger(0.1)
		.and(() -> s.ignoreHubState || hubActiveOrPassing.getAsBoolean())
		.and(driver.leftTrigger(0.1).negate())
		.and(inLaunchingTolerance).debounce(0.1, DebounceType.kFalling)
		.whileTrue(s.shootWhenReadySqueeze());

		driver.a()
		.and(() -> s.ignoreHubState || hubActiveOrPassing.getAsBoolean())
		.and(driver.leftTrigger(0.1).negate())
		.and(inLaunchingTolerance).debounce(0.1, DebounceType.kFalling)
		.whileTrue(s.presetShootWhenReadySqueeze());

		driver.leftTrigger(0.1).and(driver.rightTrigger(0.1)).whileTrue(s.shootWhenReady().alongWith(s.runIntakeIfDeployed()));

        driver.povDown().whileTrue(drive.brake());

        driver.povRight().onTrue((Commands.runOnce(() -> s.headingLockToggle = !s.headingLockToggle)).andThen(
			Commands.sequence(
				rumbleCommand(Units.Seconds.of(0.1)),
				Commands.waitSeconds(0.05),
				rumbleCommand(Units.Seconds.of(0.1)).onlyIf(() -> s.headingLockToggle == false)
			).ignoringDisable(true)
		));
    }

    public void debugControls() {
        operator.rightBumper().onTrue(
			Commands.sequence(
			Commands.runOnce(() -> intakeDeploy.useSoftLimits(false)),
			intakeDeploy.setpointCommand(Setpoint.withVoltageSetpoint(Units.Volts.of(-2)))))
			.onFalse(
				Commands.sequence(
				intakeDeploy.setpointCommand(Setpoint.withNeutralSetpoint()),
				Commands.waitSeconds(0.5),
				Commands.runOnce(() -> intakeDeploy.setCurrentPosition(IntakeDeployConstants.kDeployPosition))));
    }

    public Command rumbleCommand(Time duration) {
		return Commands.sequence(
						Commands.runOnce(() -> {
							setRumble(true);
						}),
						Commands.waitSeconds(duration.in(Units.Seconds)),
						Commands.runOnce(() -> {
							setRumble(false);
						}))
				.handleInterrupt(() -> {
					setRumble(false);
					;
				});
	}

	public void setRumble(boolean on) {
		ControlBoardConstants.mDriverController.getHID().setRumble(RumbleType.kBothRumble, on ? 1.0 : 0.0);
	}
}

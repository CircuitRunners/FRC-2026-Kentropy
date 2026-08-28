package frc.robot.subsystems.intakeRollers;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.bases.MotorSubsystem;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIO.Setpoint;

//Subsystem for rollers on the intake: pulsing in and pulsing out - on kentropy, we wont be pulsing the rollers, raising the intake up should push balls through faster
public class IntakeRollers extends MotorSubsystem<MotorIOTalonFX> {
    public static final Setpoint IDLE = Setpoint.withNeutralSetpoint();
    public static final Setpoint INTAKE = Setpoint.withVoltageSetpoint(IntakeRollerConstants.kIntakeVoltage);
	public static final Setpoint EXHAUST = Setpoint.withVoltageSetpoint(IntakeRollerConstants.kExhaustVoltage);

    public static final Setpoint SLOWTAKE = Setpoint.withVoltageSetpoint(IntakeRollerConstants.kSlowtakeVoltage);


    /**
     * Constructs a new {@code IntakeRollers} instance.
     */
    public IntakeRollers() {
        super(
            IntakeRollerConstants.getMotorIO(),
            "Intake Rollers");
    }
}
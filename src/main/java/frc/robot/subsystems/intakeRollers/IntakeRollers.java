package frc.robot.subsystems.intakeRollers;

import frc.lib.bases.MotorSubsystem;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIO.Setpoint;

//Subsystem for rollers on the intake: pulsing in and pulsing out - on kentropy, we wont be pulsing the rollers, raising the intake up should push balls through faster
public class IntakeRollers extends MotorSubsystem<MotorIOTalonFX> {
    public static final Setpoint IDLE = Setpoint.withNeutralSetpoint();
    public static final Setpoint INTAKE = Setpoint.withVoltageFOCSetpoint(IntakeRollerConstants.kIntakeVoltage);
	public static final Setpoint EXHAUST = Setpoint.withVoltageFOCSetpoint(IntakeRollerConstants.kExhaustVoltage);

    public static final Setpoint SLOWTAKE = Setpoint.withVoltageFOCSetpoint(IntakeRollerConstants.kSlowtakeVoltage);


    /**
     * Constructs a new {@code IntakeRollers} instance.
     */
    public IntakeRollers() {
        super(
            IntakeRollerConstants.getMotorIO(),
            "Intake Rollers");
    }
}
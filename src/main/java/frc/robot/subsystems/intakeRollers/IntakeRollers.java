package frc.robot.subsystems.intakeRollers;

import frc.lib.bases.MotorSubsystem;
import frc.lib.io.motor.MotorIO;
import frc.lib.io.motor.MotorIO.Setpoint;

public class IntakeRollers extends MotorSubsystem {
  public static final Setpoint IDLE = Setpoint.withNeutralSetpoint();
  public static final Setpoint INTAKE =
      Setpoint.withVoltageSetpoint(IntakeRollersConstants.INTAKE_VOLTAGE);
  public static final Setpoint EXHAUST =
      Setpoint.withVoltageSetpoint(IntakeRollersConstants.EXHAUST_VOLTAGE);

  public static final Setpoint SLOWTAKE =
      Setpoint.withVoltageSetpoint(IntakeRollersConstants.SLOWTAKE_VOLTAGE);

  /** Constructs a new {@link IntakeRollers} instance. */
  public IntakeRollers(MotorIO io) {
    super(io, "Intake Rollers");
  }
}

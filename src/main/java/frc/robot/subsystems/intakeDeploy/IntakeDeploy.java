package frc.robot.subsystems.intakeDeploy;

import frc.lib.bases.ServoMotorSubsystem;
import frc.lib.io.motor.MotorIO;
import frc.lib.io.motor.MotorIO.Setpoint;

public class IntakeDeploy extends ServoMotorSubsystem {

  public static final Setpoint IDLE = Setpoint.withCoastSetpoint();
  public static final Setpoint STOW =
      Setpoint.withMotionMagicSetpoint(IntakeDeployConstants.STOW_POSITION);
  public static final Setpoint DEPLOY =
      Setpoint.withMotionMagicSetpoint(IntakeDeployConstants.DEPLOY_POSITION);

  public IntakeDeploy(MotorIO io) {
    super(io, "Intake Deploy", IntakeDeployConstants.EPSILON_THRESHOLD);
    setCurrentPosition(IntakeDeployConstants.STOW_POSITION);
  }
}

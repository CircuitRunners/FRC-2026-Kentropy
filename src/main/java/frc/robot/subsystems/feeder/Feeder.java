package frc.robot.subsystems.feeder;

import frc.lib.bases.MotorSubsystem;
import frc.lib.io.motor.MotorIO;
import frc.lib.io.motor.MotorIO.Setpoint;

public class Feeder extends MotorSubsystem {

  public static final Setpoint IDLE = Setpoint.withNeutralSetpoint();
  public static final Setpoint FEED_FORWARD =
      Setpoint.withVoltageSetpoint(FeederConstants.FEED_FORWARD_VOLTAGE);
  public static final Setpoint FEED_BACKWARDS =
      Setpoint.withVoltageSetpoint(FeederConstants.FEED_BACKWARD_VOLTAGE);
  public static final Setpoint STUFF = Setpoint.withVoltageSetpoint(FeederConstants.STUFF_VOLTAGE);

  public Feeder(MotorIO io) {
    super(io, "Feeder");
  }
}

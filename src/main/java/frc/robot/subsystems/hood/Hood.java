package frc.robot.subsystems.hood;

import frc.lib.bases.ServoMotorSubsystem;
import frc.lib.io.motor.MotorIO;
import frc.lib.io.motor.MotorIO.Setpoint;

public class Hood extends ServoMotorSubsystem {

  public static final Setpoint ZERO = Setpoint.withPositionSetpoint(HoodConstants.MIN_ANGLE);

  public Hood(MotorIO io) {
    super(io, "Hood", HoodConstants.EPSILON_THRESHOLD, HoodConstants.getServoHomingConfig());

    setCurrentPosition(HoodConstants.MIN_ANGLE);
  }
}

package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.RPM;

import frc.lib.bases.FlywheelMotorSubsystem;
import frc.lib.io.motor.MotorIO;
import frc.lib.io.motor.MotorIO.Setpoint;

public class Shooter extends FlywheelMotorSubsystem {

  public static final Setpoint IDLE = Setpoint.withCoastSetpoint();
  public static final Setpoint STOP = Setpoint.withVelocitySetpoint(RPM.of(0));

  public static final Setpoint SPINUP = Setpoint.withVelocitySetpoint(ShooterConstants.IDLE_SPINUP);

  public Shooter(MotorIO io) {
    super(
        io,
        "Shooter",
        ShooterConstants.EPSILON_THRESHOLD,
        ShooterConstants.VELOCITY_THRESHOLD_DEBOUNCE_TIME);
  }
}

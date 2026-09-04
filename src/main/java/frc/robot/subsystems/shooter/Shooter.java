package frc.robot.subsystems.shooter;

import edu.wpi.first.units.Units;
import frc.lib.bases.FlywheelMotorSubsystem;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIO.Setpoint;

public class Shooter extends FlywheelMotorSubsystem<MotorIOTalonFX> {

    public static final Setpoint IDLE = Setpoint.withCoastSetpoint();
    public static final Setpoint STOP = Setpoint.withVelocitySetpoint(Units.RPM.of(0));
    
    public static final Setpoint SPINUP = Setpoint.withVelocitySetpoint(ShooterConstants.kIdleSpinup);

    public Shooter() {
        super(ShooterConstants.getMotorIO(),
            "Shooter", 
            ShooterConstants.kEpsilonThreshold,
            ShooterConstants.VELOCITY_THRESHOLD_DEBOUNCE_TIME
        );
    }
}

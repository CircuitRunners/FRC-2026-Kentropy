package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.Units;
import frc.lib.bases.FlywheelMotorSubsystem;
import frc.lib.io.MotorIO;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIO.Setpoint;

public class Shooter extends FlywheelMotorSubsystem<MotorIOTalonFX> {
    private enum GainProfile{
        SHOOTING,
        NOT_SHOOTING
    }
    public Shooter(){
        super(ShooterConstants.getMotorIO(), "Shooter", ShooterConstants.kEpsilonThreshold, ShooterConstants.VELOCITY_THRESHOLD_DEBOUNCE_TIME);
    }

    private GainProfile gainProfile = GainProfile.NOT_SHOOTING;

    public static final Setpoint IDLE = Setpoint.withCoastSetpoint();
    public static final Setpoint STOP = Setpoint.withVelocitySetpoint(Units.RPM.of(0.0));
    public static final Setpoint KITBOT = Setpoint.withVelocitySetpoint(Units.RPM.of(600.0));//might have to change this later
    public static final Setpoint SPINUP = Setpoint.withVelocitySetpoint(ShooterConstants.kIdleSpinup);
    public static final Setpoint JUGGLE = Setpoint.withVelocitySetpoint(ShooterConstants.kJuggleVelocity);

    public void setShootingGains(boolean isShooting){
        GainProfile nextProfile = isShooting ? GainProfile.SHOOTING : GainProfile.NOT_SHOOTING;
        if (nextProfile == gainProfile) {
            return;
        }


        ShooterConstants.VelocityGains gains = isShooting
                ? ShooterConstants.kShootingVelocityGains
                : ShooterConstants.kNotShootingVelocityGains;

        io.changeMainConfig(config -> {
            ShooterConstants.applyVelocityGains(config, gains);
            return config;
        });
        io.changeFollowerConfig(config -> {
            ShooterConstants.applyVelocityGains(config, gains);
            return config;
        });

        gainProfile = nextProfile;
    }
}





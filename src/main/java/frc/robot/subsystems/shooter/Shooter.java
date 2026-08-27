package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.hardware.TalonFX;

import frc.lib.bases.FlywheelMotorSubsystem;
import frc.lib.io.MotorIO;
import frc.lib.io.MotorIOTalonFX;

public class Shooter extends FlywheelMotorSubsystem<MotorIOTalonFX> {
    public Shooter(){
        super(ShooterConstants.getMotorIo(), "Shooter", ShooterConstants.kEpsilonThreshold, ShooterConstants.VELOCITY_THRESHOLD_DEBOUNCE_TIME);
    }
}

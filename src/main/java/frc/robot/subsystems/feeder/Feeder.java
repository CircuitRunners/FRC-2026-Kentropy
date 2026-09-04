package frc.robot.subsystems.feeder;

import frc.lib.bases.MotorSubsystem;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIO.Setpoint;

public class Feeder extends MotorSubsystem<MotorIOTalonFX>{

    public static final Setpoint IDLE = Setpoint.withNeutralSetpoint();
    public static final Setpoint FEED_FORWARD = Setpoint.withVoltageFOCSetpoint(FeederConstants.kFeedForwardVoltage);
    public static final Setpoint FEED_BACKWARDS = Setpoint.withVoltageSetpoint(FeederConstants.kFeedBackwardVoltage);
    public static final Setpoint STUFF = Setpoint.withVoltageSetpoint(FeederConstants.kStuffVoltage);

    public Feeder() {
        super(FeederConstants.getMotorIO(), "Conveyor");
    }
}
package frc.robot.subsystems.intakeDeploy;

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.bases.ServoMotorSubsystem;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIO.Setpoint;

public class IntakeDeploy extends ServoMotorSubsystem<MotorIOTalonFX> {

    public static final Setpoint IDLE = Setpoint.withCoastSetpoint();
    public static final Setpoint STOW = Setpoint.withMotionMagicSetpoint(IntakeDeployConstants.kStowPosition);
    public static final Setpoint DEPLOY = Setpoint.withMotionMagicSetpoint(IntakeDeployConstants.kDeployPosition);

    public IntakeDeploy(){
        super(
            IntakeDeployConstants.getMotorIO(), 
            "Intake Deploy",
            IntakeDeployConstants.kEpsilonThreshold
        );
        setCurrentPosition(IntakeDeployConstants.kStowPosition);
    }

    public void setMotionMagicConstraints(AngularVelocity velocity, AngularAcceleration acceleration){
        io.setDynamicMotionMagicConstraints(velocity, acceleration);
    }

    public void resetMotionMagicConstraints() {
        setMotionMagicConstraints(
                IntakeDeployConstants.kDefaultCruiseVelocity,
                IntakeDeployConstants.kDefaultAcceleration);
    }

    public Command setMotionMagicConstraintsCommand(AngularVelocity velocity, AngularAcceleration acceleration) {
        return runOnce(() -> setMotionMagicConstraints(velocity, acceleration));
    }

    public Command resetMotionMagicConstraintsCommand() {
        return runOnce(this::resetMotionMagicConstraints);
    }
}

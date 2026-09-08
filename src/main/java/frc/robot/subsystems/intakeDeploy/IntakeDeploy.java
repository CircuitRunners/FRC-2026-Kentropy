package frc.robot.subsystems.intakeDeploy;

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.bases.ServoMotorSubsystem;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIO.Setpoint;

// Subsystem for intake going up, down, and shaking
public class IntakeDeploy extends ServoMotorSubsystem<MotorIOTalonFX> {

    //Initializing intial constants i think
    // What do all these values mean? - its the setpoint (essentially preset angles), when these are used, the motor will be commanded to go to that setpoint
    public static final Setpoint IDLE = Setpoint.withCoastSetpoint();
    public static final Setpoint STOW = Setpoint.withMotionMagicSetpoint(IntakeDeployConstants.kStowPosition);
    public static final Setpoint DEPLOY = Setpoint.withMotionMagicSetpoint(IntakeDeployConstants.kDeployPosition);

    public IntakeDeploy(){
        //Look more into how this works - calls the ServoMotorSubsystem constructor, which needs the config, name, and tolerance (used to know when it reaches a setpoint)
        super(
            IntakeDeployConstants.getMotorIO(), 
            //figure out reasoininng behind this
            "Intake Deploy",
            IntakeDeployConstants.kEpsilonThreshold
        );
        //why stow? - cuz intake has to be in frame perimeter and stow is in frame perimeter, and motor needs to know that it starts in that position
        setCurrentPosition(IntakeDeployConstants.kDeployPosition);
    }

    //why? - on entropy, this was used to make the intake rise slower than it deployed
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

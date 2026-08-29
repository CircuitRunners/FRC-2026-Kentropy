package frc.robot.subsystems.superstructure;

import java.util.List;

import frc.lib.io.trigger.CANRangeSensorIO;
import frc.robot.subsystems.superstructure.SuperstructureConstants.CANRanges.BallTunnel;
import frc.robot.subsystems.superstructure.SuperstructureConstants.CANRanges.Hopper;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.bases.MotorSubsystem;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.io.MotorIOTalonFX;
import frc.robot.controlboard.ControlBoardConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.intakeRollers.IntakeRollers;

public class Superstructure extends SubsystemBase {
    private final Drive drive;
    private final IntakeRollers intakeRollers;
    
    public Superstructure(Drive drive, IntakeRollers intakeRollers) {
        this.drive = drive;
        this.intakeRollers = intakeRollers;
    }

    private boolean superstructureDone = false;
    private boolean driveReady = false;
    private boolean intakeDeployed = false;
    private boolean intakeBraked = false;
    public boolean shootOnTheMove = true;
    public boolean headingLockToggle = true;
    public boolean nearTrench = false;
    public boolean ignoreHubState = false;
    TrajectoryConfig config = new TrajectoryConfig(DriveConstants.kMaxSpeed, DriveConstants.kMaxAcceleration);

    public double maintainHeadingEpsilon = 0.25;

    private State state = State.STOW;

    // public Setpoint hoodSetpoint = Hood.ZERO;
    // public Setpoint shooterSetpoint = Shooter.STOP;
    public Rotation2d headingSetpoint = new Rotation2d();

    public AngularVelocity shooterIncrement = Units.RPM.of(0.0);


    public Command intake() {
      return Commands.parallel(
        intakeRollers.setpointCommand(IntakeRollers.INTAKE),
        Commands.either(setStateCommand(State.SHOOTINTAKE), setStateCommand(State.INTAKING), () -> state == State.SHOOTING),
        Commands.waitUntil(() -> false)).withName("Intaking")
        .finallyDo(() -> {
        intakeRollers.applySetpoint(IntakeRollers.IDLE);
        setState((state == State.SHOOTINTAKE) ? State.SHOOTING : State.DEPLOYED);});
    }

    @Override
    public void periodic() {
      SuperstructureConstants.CANRanges.update();
    }

    public boolean shouldHeadingLock() {
      return (headingLockToggle && (ControlBoardConstants.mDriverController.x().getAsBoolean() || ControlBoardConstants.mDriverController.b().getAsBoolean()));
    }

    public boolean stuffReady() {
		  return SuperstructureConstants.CANRanges.Hopper.CAN.getDebounced();
	  }

	  public boolean stuffDone() {
		  return SuperstructureConstants.CANRanges.BallTunnel.CAN.getDebounced();
	  }

    private void setState(State nextState) {
      state = nextState;
    }

    private Command setStateCommand(State nextState) {
      return Commands.runOnce(() -> setState(nextState));
    }

    public static enum State {
      STOW,
      SHOOTING,
      INTAKING,
      EXHAUST,
      DEPLOYED,
      SHOOTINTAKE,
    }
}

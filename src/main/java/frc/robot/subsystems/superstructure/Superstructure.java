package frc.robot.subsystems.superstructure;

import static frc.robot.subsystems.superstructure.Superstructure.WantedState.DEPLOYED;
import static frc.robot.subsystems.superstructure.Superstructure.WantedState.SHOOTING;
import static org.wpilib.units.Units.*;

import frc.lib.io.motor.MotorIO.Setpoint;
import frc.lib.io.trigger.SensorIOInputsAutoLogged;
import frc.lib.rebuilt.HubShiftUtil;
import frc.robot.commands.PIDToPoseCommand;
import frc.robot.shooting.ShotCalculator;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.intakeRollers.IntakeRollers;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.superstructure.SuperstructureConstants.CANRanges;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;

public class Superstructure implements Mechanism {
  private final Drive drive;
  private final Feeder feeder;
  private final Hood hood;
  private final IntakeDeploy intakeDeploy;
  private final IntakeRollers intakeRollers;
  private final Shooter shooter;

  private final StateMachine stateMachine;

  private final SensorIOInputsAutoLogged hopperInputs = new SensorIOInputsAutoLogged();
  private final SensorIOInputsAutoLogged ballTunnelInputs = new SensorIOInputsAutoLogged();

  private boolean headingLockOn = true;

  public enum WantedState {
    STOW,
    SHOOTING,
    SPIN_UP,
    INTAKING,
    OUTTAKING,
    DEPLOYED
  }

  public enum CurrentState {
    STOW,
    SHOOTING,
    SPIN_UP,
    INTAKING,
    OUTTAKING,
    DEPLOYED
  }

  private WantedState wantedState = WantedState.DEPLOYED;

  private CurrentState currentState = CurrentState.STOW;

  public Superstructure(
      Drive drive,
      Feeder feeder,
      Hood hood,
      IntakeDeploy intakeDeploy,
      IntakeRollers intakeRollers,
      Shooter shooter) {
    this.drive = drive;
    this.feeder = feeder;
    this.hood = hood;
    this.intakeDeploy = intakeDeploy;
    this.intakeRollers = intakeRollers;
    this.shooter = shooter;

    stateMachine = new StateMachine("Superstructure");

    configureStateMachine();
  }

  private void configureStateMachine() {
    State STOW = stateMachine.addState(stow());
    State SHOOTING = stateMachine.addState(shooting());
    State SPIN_UP = stateMachine.addState(spinUp());
    State INTAKING = stateMachine.addState(intaking());
    State OUTTAKING = stateMachine.addState(outtaking());
    State DEPLOYED = stateMachine.addState(deployed());

    stateMachine.setInitialState(DEPLOYED);
    DEPLOYED.switchTo(STOW).when(() -> wantedState == WantedState.STOW);
    stateMachine
        .switchFromAny(INTAKING, DEPLOYED, OUTTAKING)
        .to(SPIN_UP)
        .when(() -> wantedState == WantedState.SPIN_UP);
    DEPLOYED.switchTo(INTAKING).whenCompleteAnd(() -> wantedState == WantedState.INTAKING);
    SPIN_UP.switchTo(SHOOTING).when(readyToShoot());
  }

  public StateMachine getStateMachine() {
    return stateMachine;
  }

  public Command setWantedStateCommand(WantedState superState) {
    return run(coro -> this.wantedState = superState).named("Set Wanted State to" + superState);
  }

  public Command setCurrentStateCommand(CurrentState superState) {
    return Command.noRequirements(coro -> this.currentState = superState)
        .named("Set Current State to" + superState);
  }

  private Command shooting() {
    return run(coro -> {
          coro.await(setCurrentStateCommand(CurrentState.SHOOTING));
          coro.await(spinUp());
          coro.await(feeder.setpointCommand(Feeder.FEED_FORWARD));
        })
        .named("Shooting");
  }

  private Command spinUp() {
    return run(coro -> {
          coro.await(setCurrentStateCommand(CurrentState.SPIN_UP));
          var parameters = ShotCalculator.getInstance(drive).getParameters();
          coro.fork(
              shooter.followSetpointCommand(
                  () -> Setpoint.withVelocitySetpoint(RPM.of(parameters.flywheelSpeed()))));
          coro.fork(
              hood.followSetpointCommand(
                  () -> Setpoint.withPositionSetpoint(Degrees.of(parameters.hoodAngle()))));
          coro.await(
              new PIDToPoseCommand(
                  drive, this, new Pose2d(drive.getPose().getTranslation(), parameters.heading())));
        })
        .named("Spin Up");
  }

  public Command stuff() {
    return run(coro -> {
          coro.waitUntil(() -> stuffReady());
          while (!stuffDone()) {
            coro.await(feeder.setpointCommand(Feeder.STUFF));
            coro.yield();
          }
        })
        .whenExited(() -> feeder.applySetpoint(Feeder.IDLE))
        .named("Stuff");
  }

  public boolean stuffReady() {
    return getHopperCANRangeDebounced() && !(currentState == CurrentState.SHOOTING) && !stuffDone();
  }

  public boolean stuffDone() {
    return getTunnelCANRangeDebounced();
  }

  private Trigger readyToShoot() {
    return new Trigger(
            () ->
                shooter.spunUp()
                    && hood.nearPositionSetpoint()
                    && (!headingLockOn || aimedAtGoal() || RobotState.isAutonomous()))
        .and(hubActiveOrPassing());
  }

  private Trigger hubActiveOrPassing() {
    return new Trigger(
        () ->
            HubShiftUtil.getShiftedShiftInfo().active()
                || ShotCalculator.getInstance(drive).getParameters().passing());
  }

  public boolean hopperFull() {
    return getHopperCANRangeDebounced(); // && stuffDone()
  }

  public boolean aimedAtGoal() {
    var passing = ShotCalculator.getInstance(drive).getParameters().passing();
    return RobotState.isEnabled()
        && drive
            .getRotation()
            .getMeasure()
            .isNear(
                ShotCalculator.getInstance(drive).getParameters().heading().getMeasure(),
                passing
                    ? DriveConstants.driveYawPassToleranceDeg
                    : DriveConstants.driveYawLaunchToleranceDeg);
  }

  private Command deployed() {
    return run(coro -> {
          coro.await(setCurrentStateCommand(CurrentState.DEPLOYED));
          coro.await(intakeDeploy.setpointCommandWithWait(IntakeDeploy.DEPLOY));
          coro.await(feeder.setpointCommand(Feeder.IDLE));
        })
        .named("Deployed State");
  }

  private Command intaking() {
    return setCurrentStateCommand(CurrentState.INTAKING)
        .andThen(intakeRollers.setpointCommand(IntakeRollers.INTAKE))
        .withAutomaticName();
  }

  private Command outtaking() {
    return run(coro -> {
          coro.await(setCurrentStateCommand(CurrentState.OUTTAKING));
          coro.awaitAll(
              intakeRollers.followSetpointCommand(() -> IntakeRollers.EXHAUST),
              feeder.setpointCommand(Feeder.FEED_BACKWARDS));
        })
        .named("Outtake");
  }

  private Command stow() {
    return setCurrentStateCommand(CurrentState.STOW)
        .andThen(intakeDeploy.setpointCommand(IntakeDeploy.STOW))
        .withAutomaticName();
  }

  private Command runIntakeIfDeployed() {
    return intakeRollers.followSetpointCommand(() -> IntakeRollers.INTAKE);
  }

  public void periodic() {
    CANRanges.Hopper.CAN.updateInputs(hopperInputs);
    CANRanges.BallTunnel.CAN.updateInputs(ballTunnelInputs);

    Logger.processInputs("Hopper CANRange", hopperInputs);
    Logger.processInputs("Tunnel CANRange", ballTunnelInputs);
  }

  public boolean getHopperCANRangeDebounced() {
    return CANRanges.Hopper.DEBOUNCER.calculate(hopperInputs.triggered);
  }

  public boolean getTunnelCANRangeDebounced() {
    return CANRanges.BallTunnel.DEBOUNCER.calculate(ballTunnelInputs.triggered);
  }
}

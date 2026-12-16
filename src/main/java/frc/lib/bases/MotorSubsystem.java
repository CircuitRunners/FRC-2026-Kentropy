package frc.lib.bases;

import frc.lib.io.motor.MotorIO;
import frc.lib.io.motor.MotorIO.Setpoint;
import frc.lib.io.motor.MotorIOInputsAutoLogged;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/** Base subsystem for any subsystem that uses motors. */
public class MotorSubsystem implements Mechanism {
  protected final MotorIO io;
  protected final String name;
  protected final MotorIOInputsAutoLogged inputs = new MotorIOInputsAutoLogged();
  protected final MotorIOInputsAutoLogged[] followerInputs;
  private Setpoint setpoint = Setpoint.withNeutralSetpoint();
  private boolean enabled = true;

  /**
   * Creates a MotorSubsystem with a MotorIO and name for telemetry.
   *
   * @param io MotorIO for the subsystem.
   * @param name Name for telemetry.
   * @param tuningMode Boolean determining whether the user wants to enable tuning on the fly
   */
  public MotorSubsystem(MotorIO io, String name) {
    this.io = io;
    this.name = name;
    followerInputs = new MotorIOInputsAutoLogged[io.getFollowerCount()];
    for (int i = 0; i < followerInputs.length; i++) {
      followerInputs[i] = new MotorIOInputsAutoLogged();
    }
  }

  public void periodic() {
    io.updateInputs(inputs, followerInputs);
    Logger.processInputs(name + "/MainMotor", inputs);
    for (int i = 0; i < followerInputs.length; i++) {
      Logger.processInputs(name + "/FollowerMotor" + i, followerInputs[i]);
    }
    Logger.recordOutput(name + "/Enabled", enabled);
    Logger.recordOutput(name + "/SetpointMode", setpoint.mode.toString());
    Logger.recordOutput(name + "/SetpointBaseUnits", setpoint.baseUnits);
    Logger.recordOutput(name + "/ConfigFailed", io.getConfigFailed());
    Logger.recordOutput(name + "/ConfigFailCounter", io.getConfigFailCounter());
  }

  /**
   * Gets the last read position of the subsystem's main motor.
   *
   * @return Position of the subsystem.
   */
  public Angle getPosition() {
    return inputs.position;
  }

  /**
   * Gets the last read velocity of the subsystem's main motor.
   *
   * @return Velocity of the subsystem.
   */
  public AngularVelocity getVelocity() {
    return inputs.velocity;
  }

  /**
   * Gets the last read stator current of the subsystem's main motor.
   *
   * @return Stator current of the subsystem.
   */
  public Current getStatorCurrent() {
    return inputs.statorCurrent;
  }

  /**
   * Gets the last read supply current of the subsystem's main motor.
   *
   * @return Supply current of the subsystem.
   */
  public Current getSupplyCurrent() {
    return inputs.supplyCurrent;
  }

  public Current getFollowerSupplyCurrent() {
    double totalAmps = 0.0;
    for (MotorIOInputsAutoLogged followerInput : followerInputs) {
      totalAmps += followerInput.supplyCurrent.in(Units.Amps);
    }
    return Units.Amps.of(totalAmps);
  }

  /**
   * Gets the last read output voltage of the subsystem's main motor.
   *
   * @return Output voltage of the subsystem.
   */
  public Voltage getMotorVoltage() {
    return inputs.motorVoltage;
  }

  /**
   * Sets neutral mode to brake or coast.
   *
   * @param wantsBrake True for brake, false for coast.
   */
  public void setNeutralBrake(boolean wantsBrake) {
    io.setNeutralBrake(wantsBrake);
  }

  /**
   * Gets the last applied setpoint to the MotorIO.
   *
   * @return Last applied Setpoint.
   */
  public Setpoint getSetpoint() {
    return setpoint;
  }

  /**
   * Applies a Setpoint to the MotorIO.
   *
   * @param setpoint Setpoint to apply.
   */
  public void applySetpoint(Setpoint setpointToApply) {
    setpoint = setpointToApply;
    if (enabled) {
      setpointToApply.apply(io);
    }
  }

  /**
   * Creates a one time, instantaneus command for the subsystem to go to a given Setpoint.
   *
   * @param setpoint Setpoint to go to.
   * @return One time Command for the subsystem.
   */
  public Command setpointCommand(Setpoint setpoint) {
    return run(coro -> applySetpoint(setpoint)).named("Setpoint Command");
  }

  /**
   * Creates a continous command for the subsystem to repeatedly go to a supplied setpoint.
   *
   * @param setpoint Supplier of setpoint to go to.
   * @return Continuous Command for the subsystem.
   */
  public Command followSetpointCommand(Supplier<Setpoint> supplier) {
    return runRepeatedly(() -> applySetpoint(supplier.get()))
        .named("Follow" + supplier.get().mode + "Setpoint Command");
  }

  /**
   * Disabled this Subsystem's MotorIO. Setpoints can still be set when disabled but will not be
   * applied until re-enabled.
   */
  public void disable() {
    enabled = false;
    Setpoint.withNeutralSetpoint().apply(io);
  }

  /**
   * Enables this Subsystem's MotorIO. Immediatly applies the last set setpoint including setpoints
   * set when disabled. MotorIO is enabled by default.
   */
  public void enable() {
    enabled = true;
    setpoint.apply(io);
  }

  /**
   * Creates a command to disable this Subsystem's MotorIO.
   *
   * @return An instantaneus Command not requiring this Subsystem.
   */
  public Command disableCommand() {
    return Command.noRequirements(coro -> disable()).named("Disable MotorIO");
  }

  /**
   * Creates a command to enable this Subsystem's MotorIO.
   *
   * @return An instantaneus Command not requiring this Subsystem.
   */
  public Command enableCommand() {
    return Command.noRequirements(coro -> enable()).named("Enable MotorIO");
  }

  public boolean isEnabled() {
    return enabled;
  }

  /** Returns the current setpoint's value in base units. */
  public double getSetpointBaseUnits() {
    return setpoint.baseUnits;
  }

  /** Returns the current setpoint in the units configured by this IO implementation. */
  public double getSetpointDoubleInUnits() {
    Setpoint currentSetpoint = getSetpoint();
    return switch (currentSetpoint.mode) {
      case POSITIONPID, MOTIONMAGIC ->
          io.getAngleUnit().ofBaseUnits(currentSetpoint.baseUnits).in(io.getAngleUnit());
      case VELOCITY, MOTIONMAGIC_VELOCITY -> {
        var velocityUnit = io.getAngleUnit().per(io.getTimeUnit());
        yield velocityUnit.ofBaseUnits(currentSetpoint.baseUnits).in(velocityUnit);
      }
      case VOLTAGE -> Units.Volts.ofBaseUnits(currentSetpoint.baseUnits).in(Units.Volts);
      case DUTY_CYCLE -> Units.Percent.ofBaseUnits(currentSetpoint.baseUnits).in(Units.Percent);
      case IDLE -> currentSetpoint.baseUnits;
    };
  }
}

package frc.lib.bases;

import static org.wpilib.units.Units.*;

import frc.lib.io.motor.MotorIO;
import frc.lib.io.motor.MotorIO.Setpoint;
import frc.lib.util.Util;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.units.BaseUnits;
import org.wpilib.units.measure.*;

/** Base subsystem for any subsystem that uses motors and requires precise position control. */
public class ServoMotorSubsystem extends MotorSubsystem {
  protected final Angle epsilonThreshold;

  // Variables for handling homing logic
  protected boolean isHomingSubsystem;
  private ServoHomingConfig homingConfig;
  private boolean homing = false;
  private boolean needsToHome = true;
  private Debouncer homingDelay;

  /**
   * Creates a *non-homing* ServoMotorSubsystem with a MotorIO, name for telemetry, and threshold
   * for differences in measurement.
   *
   * @param io MotorIO for the subsystem.
   * @param name Name for telemetry.
   * @param epsilonThreshold Acceptable error range for position.
   */
  public ServoMotorSubsystem(MotorIO io, String name, Angle epsilonThreshold) {
    super(io, name);
    this.isHomingSubsystem = false;
    this.epsilonThreshold = epsilonThreshold;
  }

  /**
   * Creates a *homing* ServoMotorSubsystem with a MotorIO, name for telemetry, and threshold for
   * differences in measurement.
   *
   * @param io MotorIO for the subsystem.
   * @param name Name for telemetry.
   * @param epsilonThreshold Acceptable error range for position.
   * @param config Homing configuration.
   */
  public ServoMotorSubsystem(
      MotorIO io, String name, Angle epsilonThreshold, ServoHomingConfig config) {
    this(io, name, epsilonThreshold);
    this.isHomingSubsystem = true;
    homingConfig = config;
    homingDelay = new Debouncer(homingConfig.kHomingTimeout.in(Seconds), DebounceType.RISING);
  }

  @Override
  public void periodic() {
    super.periodic();
    if (isHomingSubsystem) {
      if (needsToHome && setpointNearHome() && nearHomingLocation()) {
        homing = true;
        useSoftLimits(false);
        homingDelay = new Debouncer(homingConfig.kHomingTimeout.in(Seconds), DebounceType.RISING);
      }
      if (homing) {
        super.applySetpoint(Setpoint.withVoltageSetpoint(homingConfig.kHomingVoltage));
        if (homingDelay.calculate(
            Math.abs(getVelocity().baseUnitMagnitude())
                    < homingConfig.kSetHomedVelocity.baseUnitMagnitude()
                && RobotState.isEnabled())) {
          setCurrentPosition(homingConfig.kHomePosition);
          applySetpoint(Setpoint.withMotionMagicSetpoint(homingConfig.kHomePosition));
          useSoftLimits(true);
          needsToHome = false;
        }
      }
      Logger.recordOutput(name + "/Homing", homing);
      Logger.recordOutput(name + "/NeedsToHome", needsToHome);
    }
  }

  /**
   * Determines whether the currently set setpoint is near subsystem's home position.
   *
   * @return True if setpoint is near the home position, false if not.
   */
  public boolean setpointNearHome() {
    return getSetpoint().mode.isPositionControl()
        && Util.epsilonEquals(
            getSetpointBaseUnits(),
            homingConfig.kHomePosition.baseUnitMagnitude(),
            epsilonThreshold.baseUnitMagnitude());
  }

  /**
   * Determines whether the subsystem is near it's homing position.
   *
   * @return True if currently near home position, false if not.
   */
  public boolean nearHomingLocation() {
    return nearPosition(homingConfig.kHomePosition);
  }

  /**
   * Determines whether the subsystem is near it's position setpoint.
   *
   * @return True if currently near setpoint, false if not. Returns false if not in position
   *     control.
   */
  public boolean nearPositionSetpoint() {
    return (getSetpoint().mode.isPositionControl()) && nearPosition(getPosition());
  }

  /**
   * Gets the current setpoint value of the MotorIO using units of the MotorIO.
   *
   * @return Setpoint in mechanism units.
   */
  public double getSetpointDoubleInUnits() {
    return super.getSetpointDoubleInUnits();
  }

  /**
   * Determines whether the subsystem is near a given position.
   *
   * @param mechanismPosition Position to compare to.
   * @return True if near provided position, false if not.
   */
  public boolean nearPosition(Angle mechanismPosition) {
    return Util.epsilonEquals(
        getPosition().in(BaseUnits.AngleUnit),
        mechanismPosition.in(BaseUnits.AngleUnit),
        epsilonThreshold.in(BaseUnits.AngleUnit));
  }

  /**
   * Determines whether the subsystem is near a given position.
   *
   * @param mechanismPosition Position to compare to.
   * @param epsilon Acceptable error range for position
   * @return True if near provided position, false if not.
   */
  public boolean nearPosition(Angle mechanismPosition, Angle epsilon) {
    return Util.epsilonEquals(
        getPosition().in(BaseUnits.AngleUnit),
        mechanismPosition.in(BaseUnits.AngleUnit),
        epsilon.in(BaseUnits.AngleUnit));
  }

  @Override
  public void applySetpoint(Setpoint setpoint) {
    super.applySetpoint(setpoint);
    if (isHomingSubsystem) {
      if (homing) {
        homing = false;
        useSoftLimits(true);
      }
      if (!setpointNearHome()) {
        needsToHome = true;
      }
    }
  }

  /**
   * Creates a Command that waits until the mechanism is near a given position.
   *
   * @param mechanismPosition Position to evaluate proximity to.
   * @return A wait command.
   */
  public Command waitForPositionCommand(Angle mechanismPosition) {
    return Command.waitUntil(
            () -> {
              return nearPosition(mechanismPosition);
            })
        .named("Wait Until Near Position");
  }

  /**
   * Creates a Command that goes to a setpoint and then waits until the mechanism is the setpoint's
   * position.
   *
   * @param mechanismPosition Position to evaluate proximity to.
   * @return A new Command to apply setpoint and wait.
   */
  public Command setpointCommandWithWait(Setpoint setpoint) {
    return run(coro -> {
          coro.fork(setpointCommand(setpoint));
          coro.waitUntil(() -> nearPosition(BaseUnits.AngleUnit.of(setpoint.baseUnits)));
        })
        .named("Setpoint Command With Wait");
  }

  /**
   * Enables or disables soft limits.
   *
   * @param enable True to enable, soft to disable.
   */
  public void useSoftLimits(boolean enable) {
    io.useSoftLimits(enable);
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
   * Set's the mechanism's current location as a given position.
   *
   * @param mechanismPosition the mechanism's position to set location as.
   */
  public void setCurrentPosition(Angle position) {
    io.setCurrentPosition(position);
  }

  /** Configuration to make a homing ServoMotorSubsystem */
  public static class ServoHomingConfig {
    public Angle kHomePosition;
    public Voltage kHomingVoltage;
    public Time kHomingTimeout;
    public AngularVelocity kSetHomedVelocity;
  }
}

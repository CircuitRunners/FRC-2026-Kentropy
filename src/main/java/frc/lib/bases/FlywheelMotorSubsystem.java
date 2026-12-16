package frc.lib.bases;

import static org.wpilib.units.Units.*;

import frc.lib.io.motor.MotorIO;
import frc.lib.io.motor.MotorIO.Setpoint;
import frc.lib.util.Util;
import org.wpilib.command3.Command;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.BaseUnits;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Time;

/** Base subsystem for any subsystem that uses motors and requires precise velocity control. */
public class FlywheelMotorSubsystem extends MotorSubsystem {
  protected final AngularVelocity epsilonThreshold;
  protected final Debouncer debouncer;

  /**
   * Creates a FlywheelMotorSubsystem with a MotorIO, name for telemetry, and threshold for
   * differences in measurement.
   *
   * @param io MotorIO for the subsystem.
   * @param name Name for telemetry.
   * @param epsilonThreshold Acceptable error range for velocity.
   */
  public FlywheelMotorSubsystem(
      MotorIO io, String name, AngularVelocity epsilonThreshold, Time debounceTime) {
    super(io, name);
    this.epsilonThreshold = epsilonThreshold;
    debouncer = new Debouncer(debounceTime.in(Seconds));
  }

  /**
   * Gets whether or not the subsystem is within an acceptable threshold of a provided velocity.
   *
   * @param velocity Velocity to check proximity to.
   * @return Whether the subsystem is acceptably near the given velocity.
   */
  public boolean nearVelocity(AngularVelocity velocity) {
    return nearVelocity(velocity, epsilonThreshold);
  }

  public boolean nearVelocity(AngularVelocity velocity, AngularVelocity epsilonToApply) {
    return Util.epsilonEquals(
        velocity.baseUnitMagnitude(),
        getVelocity().baseUnitMagnitude(),
        epsilonToApply.baseUnitMagnitude());
  }

  public boolean nearSetpointVelocity(Setpoint setpoint) {
    return nearVelocity(AngularVelocity.ofBaseUnits(setpoint.baseUnits, RPM));
  }

  public boolean nearSetpointVelocity(Setpoint setpoint, AngularVelocity epsilon) {
    return nearVelocity(AngularVelocity.ofBaseUnits(setpoint.baseUnits, RPM), epsilon);
  }

  /**
   * Gets whether or not the subsystem is within an acceptable threshold of it's velocity setpoint.
   *
   * @return Whether the subsystem is acceptably near it's setpoint's velocity. Returns false if not
   *     in velcity coontrol mode.
   */
  public boolean spunUp() {
    return nearVelocity(BaseUnits.AngleUnit.per(BaseUnits.TimeUnit).of(getSetpoint().baseUnits))
        && getSetpoint().mode.isVelocityControl();
  }

  public boolean spunUp(AngularVelocity epsilon) {
    return nearVelocity(
            BaseUnits.AngleUnit.per(BaseUnits.TimeUnit).of(getSetpoint().baseUnits), epsilon)
        && getSetpoint().mode.isVelocityControl();
  }

  public boolean spunUpDebounced() {
    return debouncer.calculate(spunUp());
  }

  public boolean spunUpDebounced(AngularVelocity epsilon) {
    return debouncer.calculate(spunUp(epsilon));
  }

  /**
   * Gets the current setpoint value of the MotorIO using units of the MotorIO.
   *
   * @return Setpoint in mechanism units.
   */
  public double getSetpointDoubleInUnits() {
    return super.getSetpointDoubleInUnits();
  }

  @Override
  public void applySetpoint(Setpoint setpoint) {
    super.applySetpoint(setpoint);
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
   * Creates a Command that waits until the mechanism is near a given velocity.
   *
   * @param flywheelVelocity Velocity to evaluate proximity to.
   * @return A wait command.
   */
  public Command waitForVelocityCommand(AngularVelocity flywheelVelocity) {
    return waitForVelocityCommand(flywheelVelocity, epsilonThreshold);
  }

  public Command waitForVelocityCommand(AngularVelocity flywheelVelocity, AngularVelocity epsilon) {
    return Command.waitUntil(
            () -> {
              return nearVelocity(flywheelVelocity, epsilon);
            })
        .named("Wait Until Near Velocity");
  }

  /**
   * Creates a Command that goes to a velocity setpoint and then waits until the mechanism is the
   * velocity setpoint's velocity.
   *
   * @param setpoint Velocity to evaluate proximity to.
   * @return A new Command to apply velocity setpoint and wait.
   */
  public Command setpointCommandWithWait(Setpoint setpoint) {
    return run(coro -> {
          coro.fork(setpointCommand(setpoint));
          coro.waitUntil(
              () ->
                  nearVelocity(BaseUnits.AngleUnit.per(BaseUnits.TimeUnit).of(setpoint.baseUnits)));
        })
        .named("Setpoint Command With Wait");
  }

  @Override
  public void periodic() {
    super.periodic();
  }
}

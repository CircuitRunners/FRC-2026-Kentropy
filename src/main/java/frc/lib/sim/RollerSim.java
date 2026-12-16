package frc.lib.sim;

import static org.wpilib.units.Units.*;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

/** Class for simulating a rolling system powerd by one or more motors like a shooter. */
public class RollerSim extends MechanismSim {
  protected final FlywheelSim sim;

  /**
   * Creates a RollerSim from provided constants.
   *
   * @param constants Constants to use for RollerSim.
   */
  public RollerSim(RollerSimConstants constants) {
    super(constants.gearing);
    sim =
        new FlywheelSim(
            Models.flywheelFromPhysicalConstants(
                constants.motor, constants.momentOfInertia, constants.gearing),
            constants.motor);
  }

  @Override
  public void setVoltage(Voltage voltage) {
    sim.setInputVoltage(voltage.in(Volts));
  }

  /** Constants for creating a RollerSim. */
  public static class RollerSimConstants {
    public DCMotor motor;
    public double gearing;
    public double momentOfInertia;
  }

  @Override
  public AngularVelocity getVelocity() {
    return Rotations.of(sim.getAngularVelocity()).per(Minute);
  }

  @Override
  public Angle getPosition() {
    return Radians.of(0.0); // Rollers don't simulate position
  }

  @Override
  public Current getStatorCurrent() {
    return Amps.of(sim.getCurrentDraw());
  }

  @Override
  protected void update(Time deltaTime) {
    sim.update(deltaTime.in(Seconds));
  }

  @Override
  public void setState(Angle angle, AngularVelocity velocity) {
    sim.setAngularVelocity(velocity.in(RadiansPerSecond));
  }
}

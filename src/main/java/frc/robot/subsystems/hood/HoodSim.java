package frc.robot.subsystems.hood;

import static org.wpilib.units.Units.*;

import frc.lib.sim.PivotSim;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

/** Hood-specific pivot simulation that includes strong static and kinetic friction. */
public class HoodSim extends PivotSim {
  private static final double MIN_SPEED_EPSILON_RAD_PER_SEC = 1e-3;
  private final double staticFrictionVolts;
  private final double kineticFrictionVolts;
  private final double stictionVelocityRadPerSec;
  private final double viscousFrictionVoltsPerRadPerSec;

  public HoodSim(
      PivotSimConstants constants,
      Voltage staticFriction,
      Voltage kineticFriction,
      AngularVelocity stictionVelocity,
      double viscousFrictionVoltsPerRadPerSec) {
    super(constants);
    this.staticFrictionVolts = staticFriction.in(Volts);
    this.kineticFrictionVolts = kineticFriction.in(Volts);
    this.stictionVelocityRadPerSec = stictionVelocity.in(RadiansPerSecond);
    this.viscousFrictionVoltsPerRadPerSec = viscousFrictionVoltsPerRadPerSec;
  }

  @Override
  public void setVoltage(Voltage voltage) {
    double requestedVolts = voltage.in(Volts);
    double velocityRadPerSec = sim.getVelocity();
    double absVelocity = Math.abs(velocityRadPerSec);
    double absRequestedVolts = Math.abs(requestedVolts);

    // Hold position when commanded torque is too small to break static friction.
    if (absVelocity < stictionVelocityRadPerSec && absRequestedVolts < staticFrictionVolts) {
      sim.setInputVoltage(0.0);
      return;
    }

    double frictionDirection =
        absVelocity > MIN_SPEED_EPSILON_RAD_PER_SEC
            ? Math.signum(velocityRadPerSec)
            : Math.signum(requestedVolts);
    double normalizedVelocity =
        absVelocity / Math.max(stictionVelocityRadPerSec, MIN_SPEED_EPSILON_RAD_PER_SEC);
    double staticToKineticBlend = Math.exp(-normalizedVelocity * normalizedVelocity);
    double coulombFrictionVolts =
        kineticFrictionVolts + (staticFrictionVolts - kineticFrictionVolts) * staticToKineticBlend;
    double frictionVolts =
        frictionDirection * coulombFrictionVolts
            + velocityRadPerSec * viscousFrictionVoltsPerRadPerSec;
    double netVolts = requestedVolts - frictionVolts;

    sim.setInputVoltage(Math.clamp(netVolts, -12.0, 12.0));
  }
}

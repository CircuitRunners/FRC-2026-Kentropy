package frc.lib.sim;

import edu.wpi.first.units.Measure;
import edu.wpi.first.units.Unit;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;

/**
 * Abstract class for simulatable mechanisms.
 */
public abstract class MechanismSim {
	private Time lastTimeStamp;
	private final double gearing;
	private Voltage appliedVoltage = Units.Volts.of(0.0);
	private double freeCurrentAmps = 0.0;

	/**
	 * Converts mechanism units to rotor units by accounting for gearing.
	 *
	 * @param mechansim Mechanism units.
	 * @return Rotor units.
	 */
	public <U extends Unit> Measure<U> mechanismToRotor(Measure<U> mechanism) {
		return mechanism.times(gearing);
	}

	/**
	 * Sets the motor voltage of the simulated mechanism.
	 *
	 * @param voltage Voltage to set.
	 */
	public final void setVoltage(Voltage voltage) {
		appliedVoltage = voltage;
		applyVoltage(voltage);
	}

	/**
	 * Applies a voltage to the underlying physics model.
	 *
	 * @param voltage Voltage applied to the mechanism.
	 */
	protected abstract void applyVoltage(Voltage voltage);

	/**
	 * No-load current of the motor group, drawn while the mechanism is powered.
	 *
	 * @param freeCurrentAmps Free current of every motor in the mechanism, in amps.
	 */
	protected final void setFreeCurrentAmps(double freeCurrentAmps) {
		this.freeCurrentAmps = freeCurrentAmps;
	}

	/**
	 * Battery current for the applied voltage. The physics model supplies the torque-producing
	 * current, and the motor's free current is added so a mechanism that is running, not only
	 * accelerating, still draws current.
	 *
	 * @param supplyVoltage Bus voltage the motor controller is powered from.
	 * @return Current drawn from the supply.
	 */
	public Current getSupplyCurrent(Voltage supplyVoltage) {
		double busVolts = supplyVoltage.in(Units.Volts);
		if (busVolts < 1.0) {
			busVolts = 12.0;
		}
		double appliedVolts = appliedVoltage.in(Units.Volts);
		double statorAmps = getStatorCurrent().in(Units.Amps);
		double supplyAmps = statorAmps * appliedVolts / busVolts;
		if (Math.abs(appliedVolts) > 0.05) {
			double dutyCycle = Math.min(Math.abs(appliedVolts) / 12.0, 1.0);
			supplyAmps += Math.copySign(freeCurrentAmps * dutyCycle, appliedVolts);
		}
		return Units.Amps.of(supplyAmps);
	}

	/**
	 * Gets the mechansim position of the simulated system.
	 *
	 * @return Position of mechanism.
	 */
	public abstract Angle getPosition();

	/**
	 * Gets the mechansim velcocity of the simulated system.
	 *
	 * @return Velocity of mechanism.
	 */
	public abstract AngularVelocity getVelocity();

	/**
	 * Gets the stator current of the simulated system.
	 *
	 * @return Stator Current.
	 */
	public abstract Current getStatorCurrent();

	/**
	 * Updates the simulation based off the time since the last update.
	 *
	 * @param deltaTime The time since last update.
	 */
	protected abstract void update(Time deltaTime);

	/**
	 * Sets the simulation to be in a certain state.
	 *
	 * @param angle Angle to set.
	 * @param velocity Velocity to set.
	 */
	public abstract void setState(Angle angle, AngularVelocity velocity);

	/**
	 * Simulates the mechansim based on the change in time since the last time it was simulated.
	 */
	public void simulate() {
		Time currentTimestamp = Units.Seconds.of(Timer.getFPGATimestamp());
		update(currentTimestamp.minus(lastTimeStamp));
		lastTimeStamp = currentTimestamp;
	}

	/***
	 * Creates a MechanismSim
	 */
	protected MechanismSim(double gearing) {
		lastTimeStamp = Units.Seconds.of(Timer.getFPGATimestamp());
		this.gearing = gearing;
	}
}
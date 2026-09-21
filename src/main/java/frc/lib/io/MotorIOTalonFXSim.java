package frc.lib.io;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.Notifier;
import frc.lib.sim.MechanismSim;

/**
 * Class used to control a main TalonFX and any number of followers for a simulated mechanism.
 */
public class MotorIOTalonFXSim extends MotorIOTalonFX {
	private MechanismSim sim;
	private Notifier notifier;

	/**
	 * Creates a MotorIOTalonFX from a provided configuration.
	 *
	 * @param config Configuration to create MotorIOTalonFX from.
	 * @param simObject Object used to simulate mechanism.
	 */
	public MotorIOTalonFXSim(MotorIOTalonFXConfig config, MechanismSim simObject) {
		super(config);
		sim = simObject;

		notifier = new Notifier(() -> {
			runSimulation();
		});
		notifier.startPeriodic(0.005);
	}

	/**
	 * Gets a multipler to account for the motor inversion in the simulation state.
	 *
	 * @return -1.0 if output is inverted or 1.0 if not
	 */
	private double getMotorInvertMultiplier() {
		return config.MotorOutput.Inverted == InvertedValue.Clockwise_Positive ? -1.0 : 1.0;
	}

	private void runSimulation() {
		sim.setVoltage(Units.Volts.of(main.getSimState().getMotorVoltage()).times(getMotorInvertMultiplier()));
		sim.simulate();
		updateSimStates();
	}

	@Override
	protected void updateMotorInputs(Inputs inputsToUpdate, TalonFX motor) {
		inputsToUpdate.position = sim.getPosition();
		inputsToUpdate.velocity = sim.getVelocity();
		inputsToUpdate.motorVoltage =
				Units.Volts.of(motor.getSimState().getMotorVoltage()).times(getMotorInvertMultiplier());
		if (motor == main) {
			inputsToUpdate.statorCurrent = sim.getStatorCurrent();
			// updateSimStates holds the simulated bus at 12 V.
			inputsToUpdate.supplyCurrent = sim.getSupplyCurrent(Units.Volts.of(12.0));
		} else {
			// The physics model already includes every motor in the mechanism. Followers must not
			// report that current again or the battery total is counted once per motor.
			inputsToUpdate.statorCurrent = Units.Amps.of(0.0);
			inputsToUpdate.supplyCurrent = Units.Amps.of(0.0);
		}
	}

	/**
	 * Updates the main motor's simulation state.
	 */
	private void updateSimStates() {
		main.getSimState()
				.setRotorVelocity(sim.mechanismToRotor(sim.getVelocity().times(getMotorInvertMultiplier())).in(Units.RotationsPerSecond));
		main.getSimState()
				.setRawRotorPosition(sim.mechanismToRotor(sim.getPosition().times(getMotorInvertMultiplier())).in(Units.Rotations));
		main.getSimState().setSupplyVoltage(12.0);

		for (TalonFX follower : followers) {
			follower.getSimState()
					.setRotorVelocity(sim.mechanismToRotor(sim.getVelocity().times(getMotorInvertMultiplier())).in(Units.RotationsPerSecond));
			follower.getSimState()
					.setRawRotorPosition(sim.mechanismToRotor(sim.getPosition().times(getMotorInvertMultiplier())).in(Units.Rotations));
			follower.getSimState().setSupplyVoltage(12.0);
		}
	}
}
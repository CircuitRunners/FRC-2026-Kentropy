package frc.lib.io;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.Units;
import frc.lib.sim.YamsMechanism;
import frc.lib.sim.YamsSimulation;
import frc.robot.RobotConstants;

/**
 * TalonFX mechanism IO whose simulation is a YAMS physics model and the shared battery.
 */
public class MotorIOTalonFXSim extends MotorIOTalonFX {
	private final YamsMechanism mechanism;

	/**
	 * Creates a simulated TalonFX IO.
	 *
	 * @param config Phoenix configuration for the mechanism.
	 * @param simSpec YAMS physics for the mechanism. Ignored during replay.
	 */
	public MotorIOTalonFXSim(MotorIOTalonFXConfig config, YamsMechanism.Spec simSpec) {
		super(config);
		if (RobotConstants.isReplay()) {
			mechanism = null;
			return;
		}
		mechanism = YamsMechanism.create(main, followers, config.mainConfig, simSpec);
		YamsSimulation.register(mechanism);
	}

	@Override
	protected void updateMotorInputs(Inputs inputsToUpdate, TalonFX motor) {
		super.updateMotorInputs(inputsToUpdate, motor);
		if (mechanism == null) {
			return;
		}
		if (motor == main) {
			inputsToUpdate.statorCurrent = mechanism.getStatorCurrent();
			inputsToUpdate.supplyCurrent = mechanism.getSupplyCurrent();
		} else {
			// YAMS models the whole motor group on the main controller.
			inputsToUpdate.statorCurrent = Units.Amps.of(0.0);
			inputsToUpdate.supplyCurrent = Units.Amps.of(0.0);
		}
	}
}

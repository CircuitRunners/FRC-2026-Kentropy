package frc.lib.sim;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import frc.robot.RobotConstants;
import java.util.ArrayList;
import java.util.List;
import java.util.UUID;
import org.littletonrobotics.junction.Logger;
import yams.motorcontrollers.simulation.BatterySim;

/**
 * Shared simulated battery for every YAMS mechanism.
 *
 * <p>Each mechanism registers its supply current during {@code simIterate()}. Those currents are
 * combined with the drivetrain, and the loaded voltage is written to the simulated roboRIO so
 * later control cycles and {@code RobotController.getBatteryVoltage()} see the sag.
 */
public final class YamsSimulation {
	/** Fresh FRC sealed lead-acid pack: 18 Ah, 12.9 V open circuit, 20 mΩ. */
	private static final double CAPACITY_AMP_HOURS = 18.0;

	private static final double NOMINAL_VOLTS = 12.9;
	private static final double INTERNAL_RESISTANCE_OHMS = 0.020;
	private static final UUID DRIVE_CURRENT_ID = UUID.nameUUIDFromBytes("kentropy-drive".getBytes());

	private static final List<YamsMechanism> MECHANISMS = new ArrayList<>();
	private static double driveSupplyAmps;
	private static boolean started;

	private YamsSimulation() {}

	/**
	 * Adds a mechanism whose {@link YamsMechanism#simIterate()} participates in the shared battery.
	 *
	 * @param mechanism Mechanism to step each simulation cycle.
	 */
	public static void register(YamsMechanism mechanism) {
		MECHANISMS.add(mechanism);
	}

	/**
	 * Latest drivetrain supply current, in amps. Included in the next sag calculation.
	 *
	 * @param amps Combined drive and steer supply current.
	 */
	public static void setDriveSupplyCurrent(double amps) {
		driveSupplyAmps = amps;
	}

	/** Enables discharge modeling for a full simulated battery. No effect on a real robot or in replay. */
	public static void start() {
		if (!isPhysicsSim() || started) {
			return;
		}
		BatterySim.enableDischarge(
				CAPACITY_AMP_HOURS, Units.Volts.of(NOMINAL_VOLTS), Units.Ohms.of(INTERNAL_RESISTANCE_OHMS));
		BatterySim.resetDischarge();
		started = true;
	}

	/**
	 * Steps every registered mechanism and publishes the loaded bus voltage.
	 */
	public static void simulationPeriodic() {
		if (!isPhysicsSim()) {
			return;
		}
		start();
		for (YamsMechanism mechanism : MECHANISMS) {
			mechanism.simIterate();
		}
		double loadedVolts = BatterySim.calculateVoltage(DRIVE_CURRENT_ID, driveSupplyAmps);
		RoboRioSim.setVInVoltage(loadedVolts);
		Logger.recordOutput("Power/SimBusVoltage", loadedVolts);
		Logger.recordOutput("Power/BatteryStateOfCharge", BatterySim.getStateOfCharge());
	}

	private static boolean isPhysicsSim() {
		return RobotBase.isSimulation() && !RobotConstants.isReplay();
	}
}

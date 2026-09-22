package frc.lib.sim;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.Optional;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.ArmConfig;
import yams.mechanisms.config.FlyWheelConfig;
import yams.mechanisms.config.PivotConfig;
import yams.mechanisms.positional.Arm;
import yams.mechanisms.positional.Pivot;
import yams.mechanisms.velocity.FlyWheel;
import yams.motorcontrollers.SimSupplier;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.remote.TalonFXWrapper;

/**
 * YAMS physics model wrapped around an existing TalonFX.
 *
 * <p>Real control requests stay on the TalonFX. Each simulation cycle {@link #simIterate()} steps
 * the YAMS mechanism, which reads the applied motor output, integrates the mechanism, and writes
 * the rotor state back through Phoenix simulation.
 */
public final class YamsMechanism {
	/**
	 * Physics model to build. Flywheels and pivots use {@code DCMotorSim}. Arms use
	 * {@code SingleJointedArmSim} with gravity.
	 */
	public enum Model {
		FLYWHEEL,
		ARM,
		PIVOT
	}

	/** Constants describing one simulated mechanism. */
	public static final class Spec {
		public Model model = Model.FLYWHEEL;
		public DCMotor motor = DCMotor.getKrakenX60(1);
		public double gearing = 1.0;
		public MomentOfInertia momentOfInertia = Units.KilogramSquareMeters.of(0.02);
		public Distance armLength = Units.Inches.of(8.0);
		public Angle minHardStop = Units.Degrees.of(0.0);
		public Angle maxHardStop = Units.Degrees.of(90.0);
		public Angle startPosition = Units.Degrees.of(0.0);
	}

	private final TalonFX talon;
	private final TalonFX[] followers;
	private final SmartMotorController controller;
	private final Runnable step;

	private YamsMechanism(TalonFX talon, TalonFX[] followers, SmartMotorController controller, Runnable step) {
		this.talon = talon;
		this.followers = followers;
		this.controller = controller;
		this.step = step;
	}

	/**
	 * Builds a YAMS mechanism on a TalonFX that already has its Phoenix configuration applied.
	 *
	 * @param talon TalonFX to simulate.
	 * @param vendorConfig Phoenix configuration already applied to {@code talon}.
	 * @param spec Mechanism physics.
	 * @return Simulated mechanism.
	 */
	public static YamsMechanism create(
			TalonFX talon, TalonFX[] followers, TalonFXConfiguration vendorConfig, Spec spec) {
		// YAMS mechanism constructors require a subsystem. It is only used by YAMS-generated
		// commands, which this robot does not schedule, so it stays off the real subsystem.
		SubsystemBase simSubsystem = new SubsystemBase("YAMS " + talon.getDeviceID()) {};
		SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(simSubsystem)
				.withVendorConfig(vendorConfig)
				.withResetPreviousConfig(true)
				.withGearing(new MechanismGearing(spec.gearing))
				.withMomentOfInertia(spec.momentOfInertia);
		if (spec.model != Model.FLYWHEEL) {
			motorConfig.withStartingPosition(spec.startPosition);
		}

		TalonFXWrapper wrapper = new TalonFXWrapper(talon, spec.motor, motorConfig);
		Runnable step = switch (spec.model) {
			case FLYWHEEL -> {
				FlyWheel flywheel = new FlyWheel(new FlyWheelConfig(), wrapper);
				yield flywheel::simIterate;
			}
			case ARM -> {
				Arm arm = new Arm(
						new ArmConfig().withLength(spec.armLength).withHardLimits(spec.minHardStop, spec.maxHardStop),
						wrapper);
				yield arm::simIterate;
			}
			case PIVOT -> {
				Pivot pivot = new Pivot(
						new PivotConfig().withHardLimits(spec.minHardStop, spec.maxHardStop), wrapper);
				yield pivot::simIterate;
			}
		};
		return new YamsMechanism(talon, followers, wrapper, step);
	}

	/** Steps the mechanism physics once and mirrors the rotor onto followers. */
	public void simIterate() {
		step.run();
		double supplyVolts = RoboRioSim.getVInVoltage();
		var rotorPosition = talon.getRotorPosition().getValue();
		var rotorVelocity = talon.getRotorVelocity().getValue();
		for (TalonFX follower : followers) {
			follower.getSimState().setSupplyVoltage(supplyVolts);
			follower.getSimState().setRawRotorPosition(rotorPosition);
			follower.getSimState().setRotorVelocity(rotorVelocity);
		}
	}

	/**
	 * Torque-producing current from the physics model.
	 *
	 * @return Stator current.
	 */
	public Current getStatorCurrent() {
		return supplier().map(SimSupplier::getStatorCurrent).orElse(Units.Amps.of(0.0));
	}

	/**
	 * Supply current YAMS reports for this mechanism.
	 *
	 * @return Supply current.
	 */
	public Current getSupplyCurrent() {
		return supplier().map(SimSupplier::getSupplyCurrent).orElse(Units.Amps.of(0.0));
	}

	private Optional<SimSupplier> supplier() {
		return controller.getSimSupplier();
	}
}

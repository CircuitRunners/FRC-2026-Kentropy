package frc.lib.io;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicVelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.AngularAccelerationUnit;
import edu.wpi.first.units.TimeUnit;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Dimensionless;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.function.UnaryOperator;

/**
 * Class used to control a main TalonFX and any number of followers for a real mechanism.
 */
public class MotorIOTalonFX extends MotorIO {
	protected final TalonFX main;
	protected final TalonFX[] followers;
	protected TalonFXConfiguration config;
	protected TalonFXConfiguration followerConfig;
	private final ControlRequestGetter requestGetter;
	private AngularVelocity dynamicMotionMagicVelocity;
	private AngularAcceleration dynamicMotionMagicAcceleration;
	private Velocity<AngularAccelerationUnit> dynamicMotionMagicJerk;
	private BlockingQueue<Runnable> queue = new LinkedBlockingQueue<>();
	private ThreadPoolExecutor threadPoolExecutor =
			new ThreadPoolExecutor(1, 1, 5, java.util.concurrent.TimeUnit.MILLISECONDS, queue);

	public void applyConfig(TalonFX fx, TalonFXConfiguration config) {
		threadPoolExecutor.submit(() -> {
			for (int i = 0; i < 5; i++) {
				StatusCode result = fx.getConfigurator().apply(config);
				if (result.isOK()) {
					break;
				}
			}
		});
	}

	@Override
	public void updateInputs() {
		updateMotorInputs(inputs, main);

		for (int i = 0; i < followers.length; i++) {
			updateMotorInputs(followerInputs[i], followers[i]);
		}
	}

	/**
	 * Updates one Inputs from readings of a TalonFX motor
	 *
	 * @param inputsToUpdate Inputs to update from reading.
	 * @param motor Motor to read from.
	 */
	protected void updateMotorInputs(Inputs inputsToUpdate, TalonFX motor) {
		inputsToUpdate.position = motor.getPosition().getValue();
		inputsToUpdate.velocity = motor.getVelocity().getValue();
		inputsToUpdate.statorCurrent = motor.getStatorCurrent().getValue();
		inputsToUpdate.supplyCurrent = motor.getSupplyCurrent().getValue();
		inputsToUpdate.motorVoltage = motor.getMotorVoltage().getValue();
		inputsToUpdate.motorTemperature = motor.getDeviceTemp().getValue();
	}

	private void setControl(ControlRequest request) {
		main.setControl(request);
	}

	@Override
	public void setNeutralSetpoint() {
		setControl(new NeutralOut());
	}

	@Override
	public void setCoastSetpoint() {
		setControl(new CoastOut());
	}

	@Override
	protected void setVoltageSetpoint(Voltage voltage) {
		setControl(requestGetter.getVoltageRequest(voltage));
	}

	@Override
	protected void setVoltageFOCSetpoint(Voltage voltage) {
		setControl(requestGetter.getVoltageFOCRequest(voltage));
	}

	@Override
	protected void setDutyCycleSetpoint(Dimensionless percent) {
		setControl(requestGetter.getDutyCycleRequest(percent));
	}

	@Override
	protected void setMotionMagicSetpoint(Angle mechanismPosition) {
		setControl(requestGetter.getMotionMagicRequest(
				mechanismPosition,
				dynamicMotionMagicVelocity,
				dynamicMotionMagicAcceleration,
				dynamicMotionMagicJerk));
	}

	@Override
	protected void setMotionMagicVelocitySetpoint(
			AngularVelocity mechanismVelocity, AngularAcceleration mechanismAcceleration) {
		setControl(requestGetter.getMotionMagicVelocityRequest(mechanismVelocity, mechanismAcceleration));
	}

	public void setDynamicMotionMagicVelocity(AngularVelocity mechanismVelocity) {
		dynamicMotionMagicVelocity = mechanismVelocity;
		reapplyDynamicMotionMagicIfActive();
	}

	public void setDynamicMotionMagicAcceleration(AngularAcceleration mechanismAcceleration) {
		dynamicMotionMagicAcceleration = mechanismAcceleration;
		reapplyDynamicMotionMagicIfActive();
	}

	public void setDynamicMotionMagicJerk(Velocity<AngularAccelerationUnit> mechanismJerk) {
		dynamicMotionMagicJerk = mechanismJerk;
		reapplyDynamicMotionMagicIfActive();
	}

	public void setDynamicMotionMagicConstraints(
			AngularVelocity mechanismVelocity, AngularAcceleration mechanismAcceleration) {
		setDynamicMotionMagicVelocity(mechanismVelocity);
		setDynamicMotionMagicAcceleration(mechanismAcceleration);
	}

	public void setDynamicMotionMagicConstraints(
			AngularVelocity mechanismVelocity,
			AngularAcceleration mechanismAcceleration,
			Velocity<AngularAccelerationUnit> mechanismJerk) {
		setDynamicMotionMagicConstraints(mechanismVelocity, mechanismAcceleration);
		setDynamicMotionMagicJerk(mechanismJerk);
	}

	@Override
	protected void setVelocitySetpoint(AngularVelocity mechanismVelocity) {
		setControl(requestGetter.getVelocityRequest(mechanismVelocity));
	}

	@Override
	protected void setVelocityVoltageSetpoint(AngularVelocity mechanismVelocity) {
		setControl(requestGetter.getVelocityVoltageRequest(mechanismVelocity));
	}

	@Override
	protected void setPositionSetpoint(Angle mechanismPosition) {
		setControl(requestGetter.getPositionRequest(mechanismPosition));
	}

	@Override
	public void setCurrentPosition(Angle mechanismPosition) {
		threadPoolExecutor.submit(() -> {
			main.setPosition(mechanismPosition);
		});
	}

	@Override
	public void zeroSensors() {
		setCurrentPosition(Units.Rotations.of(0.0));
	}

	private void setNeutralMode(TalonFX fx, NeutralModeValue neutralMode) {
		SmartDashboard.putNumber("TALON FX NEUTRAL MODE SET!!", Timer.getFPGATimestamp());
		threadPoolExecutor.submit(() -> {
			fx.setNeutralMode(neutralMode);
		});
	}

	private void reapplyDynamicMotionMagicIfActive() {
		if (!getEnabled() || getSetpoint().mode != Mode.MOTIONMAGIC) {
			return;
		}

		setMotionMagicSetpoint(unitType.ofBaseUnits(getSetpoint().baseUnits));
	}

	@Override
	public void setNeutralBrake(boolean wantsBrake) {
		NeutralModeValue neutralMode = wantsBrake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
		config.MotorOutput.NeutralMode = neutralMode;
		setNeutralMode(main, neutralMode);
		for (TalonFX talon : followers) {
			setNeutralMode(talon, neutralMode);
		}
	}

	@Override
	public void useSoftLimits(boolean enable) {
		UnaryOperator<TalonFXConfiguration> configChanger = (config) -> {
			config.SoftwareLimitSwitch.ForwardSoftLimitEnable = enable;
			config.SoftwareLimitSwitch.ReverseSoftLimitEnable = enable;
			return config;
		};

		changeMainConfig(configChanger);
	}

	/**
	 * Applies a TalonFXConfiguration to the main motor.
	 *
	 * @param configuration Configuration to apply.
	 */
	public void setMainConfig(TalonFXConfiguration configuration) {
		config = configuration;
		applyConfig(main, config);
	}

	/**
	 * Changes the currently applied main TalonFXConfiguration and applies the new configuration to the main motor.
	 *
	 * @param configChanger Mutating operation to apply on the current configuration.
	 */
	public void changeMainConfig(UnaryOperator<TalonFXConfiguration> configChanger) {
		setMainConfig(configChanger.apply(config));
	}

	/**
	 * Applies a TalonFXConfiguration to all follower motors.
	 *
	 * @param configuration Configuration to apply.
	 */
	public void setFollowerConfig(TalonFXConfiguration configuration) {
		followerConfig = configuration;
		for (TalonFX talon : followers) {
			applyConfig(talon, followerConfig);
		}
	}

	/**
	 * Changes the currently applied follower TalonFXConfiguration and applies the new configuration to all follower motors.
	 *
	 * @param configChanger Mutating operation to apply on the current configuration.
	 */
	public void changeFollowerConfig(UnaryOperator<TalonFXConfiguration> configChanger) {
		setFollowerConfig(configChanger.apply(followerConfig));
	}

	/**
	 * Creates a MotorIOTalonFX from a provided configuration.
	 *
	 * @param config Configuration to create MotorIOTalonFX from.
	 */
	public MotorIOTalonFX(MotorIOTalonFXConfig config) {
		super(config.unit, config.time, config.followerIDs.length);
		requestGetter = config.requestGetter;
		dynamicMotionMagicVelocity =
				Units.RotationsPerSecond.of(config.mainConfig.MotionMagic.MotionMagicCruiseVelocity);
		dynamicMotionMagicAcceleration =
				Units.RotationsPerSecondPerSecond.of(config.mainConfig.MotionMagic.MotionMagicAcceleration);
		dynamicMotionMagicJerk = Units.RotationsPerSecondPerSecond.per(Units.Second).of(
				config.mainConfig.MotionMagic.MotionMagicJerk);
		main = new TalonFX(config.mainID, config.mainBus);
		setMainConfig(config.mainConfig);

		followers = new TalonFX[config.followerIDs.length];
		for (int i = 0; i < config.followerIDs.length; i++) {
			followers[i] = new TalonFX(config.followerIDs[i], config.followerBuses[i]);
			followers[i].setControl(new Follower(config.mainID, config.followerMotorAlignment[i]));
		}

		setFollowerConfig(followerConfig);
	}

	/**
	 * Configuration for a MotorIOTalonFX. Motion magic control is on slot 0, velocity on slot 1, and position PID on slot 2.
	 */
	public static class MotorIOTalonFXConfig {
		public AngleUnit unit = Units.Rotations;
		public TimeUnit time = Units.Seconds;
		public int mainID = -1;
		public CANBus mainBus = new CANBus("ASSIGN_BUS");
		public TalonFXConfiguration mainConfig = new TalonFXConfiguration();
		public int[] followerIDs = new int[0];
		public CANBus[] followerBuses = new CANBus[0];
		public TalonFXConfiguration followerConfig = mainConfig;
		public MotorAlignmentValue[] followerMotorAlignment = new MotorAlignmentValue[0]; // either aligned or opposed
		public ControlRequestGetter requestGetter = new ControlRequestGetter();
	}

	public static class ControlRequestGetter {
		public ControlRequest getVoltageRequest(Voltage voltage) {
			return new VoltageOut(voltage.in(Units.Volts)).withEnableFOC(false);
		}

		public ControlRequest getVoltageFOCRequest(Voltage voltage) {
			return new VoltageOut(voltage.in(Units.Volts)).withEnableFOC(true);
		}

		public ControlRequest getDutyCycleRequest(Dimensionless percent) {
			return new DutyCycleOut(percent.in(Units.Percent));
		}

		public ControlRequest getMotionMagicRequest(
				Angle mechanismPosition,
				AngularVelocity mechanismVelocity,
				AngularAcceleration mechanismAcceleration,
				Velocity<AngularAccelerationUnit> mechanismJerk) {
			return new DynamicMotionMagicVoltage(mechanismPosition, mechanismVelocity, mechanismAcceleration)
					.withJerk(mechanismJerk)
					.withSlot(0)
					.withEnableFOC(true);
		}

		public ControlRequest getVelocityRequest(AngularVelocity mechanismVelocity) {
			return new VelocityTorqueCurrentFOC(mechanismVelocity).withSlot(1);
		}

		public ControlRequest getMotionMagicVelocityRequest(
				AngularVelocity mechanismVelocity, AngularAcceleration mechanismAcceleration) {
			return new MotionMagicVelocityTorqueCurrentFOC(mechanismVelocity)
					.withAcceleration(mechanismAcceleration)
					.withSlot(1);
		}

		public ControlRequest getPositionRequest(Angle mechanismPosition) {
			return new MotionMagicTorqueCurrentFOC(mechanismPosition).withSlot(2);
		}

		public ControlRequest getVelocityVoltageRequest(AngularVelocity mechanismVelocity) {
			return new VelocityVoltage(mechanismVelocity).withSlot(2).withEnableFOC(true);
		}
	}
}



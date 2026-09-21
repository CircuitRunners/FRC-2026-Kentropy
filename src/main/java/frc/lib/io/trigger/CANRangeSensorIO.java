package frc.lib.io.trigger;

import static edu.wpi.first.units.Units.Meters;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.hardware.CANrange;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.util.sendable.SendableBuilder;
import frc.lib.logging.LogUtil;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class CANRangeSensorIO extends SensorIO {

	protected final CANrange range;
	protected final CANRangeTriggerIOConfig config;

	private final CANRangeTriggerIOInputs inputs = new CANRangeTriggerIOInputs();
	private final CANRangeLoggedInputs loggedInputs = new CANRangeLoggedInputs();

	public CANRangeSensorIO(CANRangeTriggerIOConfig config, Time debounceTime) {
		super(debounceTime, config.name);
		this.config = config;
		range = new CANrange(config.portID(), config.bus());
		StatusCode endResultCode = StatusCode.TxTimeout;
		for (int i = 0; i < config.numMaxAppliedConfig; i++) {
			if ((endResultCode = range.getConfigurator().apply(config.deviceConfig)).isOK()) {
				break;
			}
		}
		if (endResultCode.isError()) {
			LogUtil.timestampError("UNABLE TO CREATE CANRANGE " + config.name);
			throw new RuntimeException("Failed to create object");
		}
	}

	@Override
	public void update() {
		super.update();
		inputs.signalStrength = range.getSignalStrength().getValueAsDouble();
		inputs.distance = range.getDistance().getValue();
		loggedInputs.signalStrength = inputs.signalStrength;
		loggedInputs.distanceMeters = inputs.distance.in(Meters);
		Logger.processInputs("Sensors/" + config.name(), loggedInputs);
	}

	@Override
	public boolean get() {
		return inputs.signalStrength >= (config.minSignalStrengthThreshold)
				&& inputs.distance.lte(config.maxDistanceThreshold);
	}

	@Override
	public void initSendable(SendableBuilder builder) {
		builder.addBooleanProperty(name + "/HeartBeat", range::isConnected, null);
		builder.addDoubleProperty(name + "/Distance", () -> inputs.distance.in(Meters), null);
		builder.addDoubleProperty(name + "/Signal Strength", () -> inputs.signalStrength, null);
		// builder.addBooleanProperty(name + "Within CAN Range", () -> Superstructure.withinCANRange(), null);
	}

	public record CANRangeTriggerIOConfig(
			int portID,
			CANBus bus,
			int numMaxAppliedConfig,
			CANrangeConfiguration deviceConfig,
			double minSignalStrengthThreshold,
			Distance maxDistanceThreshold,
			String name) {}

	private class CANRangeTriggerIOInputs {
		private double signalStrength = 0.0;
		private Distance distance = Units.Meters.of(0.0);
	}

	/** Hardware sample used for replay. Threshold checks stay in user code. */
	public static class CANRangeLoggedInputs implements LoggableInputs {
		public double signalStrength = 0.0;
		public double distanceMeters = 0.0;

		@Override
		public void toLog(LogTable table) {
			table.put("SignalStrength", signalStrength);
			table.put("DistanceMeters", distanceMeters);
		}

		@Override
		public void fromLog(LogTable table) {
			signalStrength = table.get("SignalStrength", signalStrength);
			distanceMeters = table.get("DistanceMeters", distanceMeters);
		}
	}
}
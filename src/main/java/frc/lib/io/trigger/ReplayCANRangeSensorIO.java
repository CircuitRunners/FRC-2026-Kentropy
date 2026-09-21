package frc.lib.io.trigger;

import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.units.measure.Time;
import frc.lib.io.trigger.CANRangeSensorIO.CANRangeLoggedInputs;
import frc.lib.io.trigger.CANRangeSensorIO.CANRangeTriggerIOConfig;
import org.littletonrobotics.junction.Logger;

/** Serves logged CANrange samples during AdvantageKit replay. Does not open a CAN device. */
public class ReplayCANRangeSensorIO extends SensorIO {
	private final CANRangeTriggerIOConfig config;
	private final CANRangeLoggedInputs inputs = new CANRangeLoggedInputs();

	public ReplayCANRangeSensorIO(CANRangeTriggerIOConfig config, Time debounceTime) {
		super(debounceTime, config.name());
		this.config = config;
	}

	@Override
	public void update() {
		super.update();
		Logger.processInputs("Sensors/" + config.name(), inputs);
	}

	@Override
	public boolean get() {
		return inputs.signalStrength >= config.minSignalStrengthThreshold()
				&& inputs.distanceMeters <= config.maxDistanceThreshold().in(Meters);
	}
}

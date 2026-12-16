package frc.lib.io.trigger;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.hardware.CANrange;
import org.wpilib.units.measure.Distance;

public class CANRangeSensorIO implements SensorIO {

  protected final CANrange range;
  protected final CANRangeTriggerIOConfig config;

  private final StatusSignal<Distance> distance;
  private final StatusSignal<Double> signalStrength;

  public CANRangeSensorIO(CANRangeTriggerIOConfig config) {
    this.config = config;
    range = new CANrange(config.portID(), config.bus());

    StatusCode endResultCode = StatusCode.TxTimeout;
    for (int i = 0; i < config.numMaxAppliedConfig; i++) {
      if ((endResultCode = range.getConfigurator().apply(config.deviceConfig)).isOK()) {
        break;
      }
    }
    if (endResultCode.isError()) {
      // LogUtil.timestampError("UNABLE TO CREATE CANRANGE " + config.name);
      throw new RuntimeException("Failed to create object");
    }

    distance = range.getDistance();
    signalStrength = range.getSignalStrength();
  }

  @Override
  public void updateInputs(SensorIOInputs inputs) {
    inputs.connected = BaseStatusSignal.refreshAll(distance, signalStrength).isOK();
    inputs.signalStrength = signalStrength.getValueAsDouble();
    inputs.distance = distance.getValue();
    inputs.triggered =
        inputs.connected
            && inputs.signalStrength >= (config.minSignalStrengthThreshold)
            && inputs.distance.lte(config.maxDistanceThreshold);
  }

  public record CANRangeTriggerIOConfig(
      int portID,
      CANBus bus,
      int numMaxAppliedConfig,
      CANrangeConfiguration deviceConfig,
      double minSignalStrengthThreshold,
      Distance maxDistanceThreshold,
      String name) {}
}

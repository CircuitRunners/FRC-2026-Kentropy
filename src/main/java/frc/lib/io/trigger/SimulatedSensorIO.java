package frc.lib.io.trigger;

import java.util.function.BooleanSupplier;
import org.wpilib.units.measure.Time;

public class SimulatedSensorIO implements SensorIO {

  private final BooleanSupplier condition;

  public SimulatedSensorIO(BooleanSupplier condition, Time debounceTime) {
    this.condition = condition;
  }

  @Override
  public void updateInputs(SensorIOInputs inputs) {
    inputs.connected = true;
    inputs.triggered = condition.getAsBoolean();
  }
}

package frc.lib.io.trigger;

import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.units.measure.Time;

public class DigitalInputSensorIO implements SensorIO {

  private final DigitalInput input;

  public DigitalInputSensorIO(int dioChannel, Time debounceTime) {
    this.input = new DigitalInput(dioChannel);
  }

  @Override
  public void updateInputs(SensorIOInputs inputs) {
    inputs.connected = true;
    inputs.triggered = input.get();
  }
}
